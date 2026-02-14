#include "tracking_planner.h"
#include <iostream>
#include <thread>
#include <chrono>
#include <vector>
#include <string>
#include <fstream>
#include <cstdlib>
#include <ctime>
#include <random>
#include <algorithm>

using namespace std;

// 生成随机地图
void generateRandomMap(const string& filename, int width, int height, double obstacleProb) {
    ofstream out(filename);
    if (!out.is_open()) return;

    unsigned long long seed = static_cast<unsigned long long>(chrono::high_resolution_clock::now().time_since_epoch().count());
    mt19937 gen(static_cast<unsigned int>(seed));
    uniform_real_distribution<> dis(0.0, 1.0);

    for (int i = 0; i < height; ++i) {
        for (int j = 0; j < width; ++j) {
            if (dis(gen) < obstacleProb) {
                out << "#";
            } else {
                out << ".";
            }
        }
        out << "\n";
    }
    out.close();
}

void saveLog(const vector<string>& mapData,
             const vector<pair<pair<int, int>, pair<int, int>>>& history,
             const vector<vector<pair<int, int>>>& pathHistory,
             const vector<vector<char>>& exploredHistory,
             const vector<set<int>>& exploredCellsHistory,
             int mapWidth,
             const string& filename) {
    ofstream out(filename);
    if (!out.is_open()) {
        cerr << "Failed to open log file: " << filename << endl;
        return;
    }

    out << "window.simulationData = {\n";
    out << "  \"map\": {\n";
    out << "    \"height\": " << mapData.size() << ",\n";
    out << "    \"width\": " << (mapData.empty() ? 0 : mapData[0].size()) << ",\n";
    out << "    \"data\": [\n";
    for (size_t i = 0; i < mapData.size(); ++i) {
        out << "      \"" << mapData[i] << "\"" << (i < mapData.size() - 1 ? "," : "") << "\n";
    }
    out << "    ]\n";
    out << "  },\n";
    out << "  \"steps\": [\n";

    for (size_t i = 0; i < history.size(); ++i) {
        out << "    {\n";
        out << "      \"step\": " << i << ",\n";
        out << "      \"uav\": [" << history[i].first.first << ", " << history[i].first.second << "],\n";
        out << "      \"target\": [" << history[i].second.first << ", " << history[i].second.second << "],\n";

        // 保存路径
        out << "      \"path\": [";
        if (i < pathHistory.size()) {
            const auto& p = pathHistory[i];
            for (size_t j = 0; j < p.size(); ++j) {
                out << "[" << p[j].first << "," << p[j].second << "]" << (j < p.size() - 1 ? "," : "");
            }
        }
        out << "],\n";

        // 保存已探索的地图状态
        out << "      \"exploredMap\": \"";
        if (i < exploredHistory.size()) {
            for (char c : exploredHistory[i]) {
                out << c;
            }
        }
        out << "\",\n";

        // 保存已探索的格子集合
        out << "      \"exploredCells\": [";
        if (i < exploredCellsHistory.size()) {
            bool first = true;
            for (int cell : exploredCellsHistory[i]) {
                if (!first) out << ",";
                out << cell;
                first = false;
            }
        }
        out << "]\n";

        out << "    }" << (i < history.size() - 1 ? "," : "") << "\n";
    }

    out << "  ]\n";
    out << "};\n";
    cout << "Log saved to " << filename << endl;
}

// 模拟运行所需的基础配置
struct SimConfig {
    int width;
    int height;
    string mapPath;
    bool generate;
};

// 坐标换算与地图合法性判断工具
struct CoordHelper {
    int width;
    int height;
    int x_bias;
    int y_bias;

    int getCol(int x) const { return x + x_bias; }
    int getRow(int y) const { return y_bias - y; }
    int getX(int col) const { return col - x_bias; }
    int getY(int row) const { return y_bias - row; }

    // 判断物理坐标是否是可通行栅格
    bool isFree(const vector<string>& mapData, int x, int y) const {
        int c = getCol(x);
        int r = getRow(y);
        if (r < 0 || r >= height || c < 0 || c >= width) return false;
        return mapData[r][c] == '.';
    }
};

// 解析运行参数并裁剪到合理范围
SimConfig parseArgs(int argc, char** argv) {
    SimConfig cfg;
    cfg.width = 100;
    cfg.height = 100;
    cfg.mapPath = "maps/random_map.txt";
    cfg.generate = true;

    if (argc >= 3) {
        cfg.width = atoi(argv[1]);
        cfg.height = atoi(argv[2]);
    }
    if (cfg.width < 20) cfg.width = 20;
    if (cfg.height < 20) cfg.height = 20;
    if (cfg.width > 500) cfg.width = 500;
    if (cfg.height > 500) cfg.height = 500;

    if (argc >= 4) {
        cfg.mapPath = argv[3];
        cfg.generate = false;
    }

    return cfg;
}

// 生成或读取地图数据
bool loadMapData(const SimConfig& cfg, vector<string>& mapData) {
    if (cfg.generate) {
        generateRandomMap(cfg.mapPath, cfg.width, cfg.height, 0.15);
    }

    ifstream mapFile(cfg.mapPath);
    if (!mapFile.is_open()) return false;
    string line;
    while (mapFile >> line) mapData.push_back(line);
    return !mapData.empty();
}

// 根据地图尺寸构建坐标换算器
CoordHelper buildCoordHelper(const vector<string>& mapData) {
    CoordHelper helper;
    helper.height = static_cast<int>(mapData.size());
    helper.width = mapData.empty() ? 0 : static_cast<int>(mapData[0].size());
    helper.x_bias = helper.width / 2;
    helper.y_bias = helper.height / 2;
    return helper;
}

// 随机挑选合法起点与终点，确保初始距离
bool pickStartAndTarget(const CoordHelper& helper, const vector<string>& mapData, pair<int, int>& uav, pair<int, int>& target) {
    int max_attempts = 10000;
    int attempts = 0;
    do {
        uav.first = helper.getX(rand() % helper.width);
        uav.second = helper.getY(rand() % helper.height);
        attempts++;
        if (attempts > max_attempts) return false;
    } while (!helper.isFree(mapData, uav.first, uav.second));

    attempts = 0;
    do {
        target.first = helper.getX(rand() % helper.width);
        target.second = helper.getY(rand() % helper.height);
        attempts++;
        if (attempts > max_attempts) {
            if (helper.isFree(mapData, target.first, target.second)) break;
        }
    } while (!helper.isFree(mapData, target.first, target.second) || (abs(target.first - uav.first) + abs(target.second - uav.second) < 20));

    return true;
}

// 将规划器路径索引转换为物理坐标路径
vector<pair<int, int>> buildPhysicalPath(const vector<int>& gridPath, const CoordHelper& helper) {
    vector<pair<int, int>> physPath;
    physPath.reserve(gridPath.size());
    for (int idx : gridPath) {
        int c = idx % helper.width;
        int r = idx / helper.width;
        physPath.push_back({helper.getX(c), helper.getY(r)});
    }
    return physPath;
}

// 记录当前步数据与路径
void recordStep(const pair<int, int>& currentPos,
                const pair<int, int>& targetPos,
                trackingplanner::TrackingPlanner& planner,
                const CoordHelper& helper,
                vector<pair<pair<int, int>, pair<int, int>>>& history,
                vector<vector<pair<int, int>>>& pathHistory,
                vector<vector<char>>& exploredHistory,
                vector<set<int>>& exploredCellsHistory) {
    history.push_back({currentPos, targetPos});
    vector<int> gridPath = planner.getPath();
    pathHistory.push_back(buildPhysicalPath(gridPath, helper));

    // 记录当前的探索地图状态
    exploredHistory.push_back(planner.getExploredMap());
    exploredCellsHistory.push_back(planner.getExploredCells());
}

// 依据评分策略移动目标点并更新规划器目标
void moveTarget(const CoordHelper& helper,
                const vector<string>& mapData,
                const pair<int, int>& currentPos,
                pair<int, int>& targetPos,
                pair<int, int>& lastTargetMove,
                trackingplanner::TrackingPlanner& planner) {
    vector<pair<int, int>> moves = {{0,1}, {0,-1}, {1,0}, {-1,0}};
    vector<pair<int, int>> valid_moves;

    for (auto m : moves) {
        if (helper.isFree(mapData, targetPos.first + m.first, targetPos.second + m.second)) {
            valid_moves.push_back(m);
        }
    }

    if (valid_moves.empty()) return;

    pair<int, int> best_move = {0, 0};
    double best_score = -1e9;
    int cur_c = helper.getCol(targetPos.first);
    int cur_r = helper.getRow(targetPos.second);
    int cur_edge_dist = min(min(cur_c, helper.width - 1 - cur_c), min(cur_r, helper.height - 1 - cur_r));

    for (auto m : valid_moves) {
        double score = 0;
        int nx = targetPos.first + m.first;
        int ny = targetPos.second + m.second;

        double dist = abs(nx - currentPos.first) + abs(ny - currentPos.second);
        score += dist * 1.5;

        if (m.first == lastTargetMove.first && m.second == lastTargetMove.second) {
            score += 3.0;
        }

        int nc = helper.getCol(nx);
        int nr = helper.getRow(ny);
        int edge_dist = min(min(nc, helper.width - 1 - nc), min(nr, helper.height - 1 - nr));
        score += edge_dist * 0.8;
        score += (edge_dist - cur_edge_dist) * 2.5;

        double rand_val = (double)(rand() % 100) / 50.0;
        score += rand_val;

        if (score > best_score) {
            best_score = score;
            best_move = m;
        }
    }

    targetPos.first += best_move.first;
    targetPos.second += best_move.second;
    lastTargetMove = best_move;

    planner.updateNextTarget(targetPos.first, targetPos.second);
    cout << "Target moved to (" << targetPos.first << ", " << targetPos.second << ")" << endl;
}

int main(int argc, char** argv) {
    // 随机种子
    srand(time(0));

    // 初始化配置与地图
    SimConfig cfg = parseArgs(argc, argv);
    cout << "Start generation: " << cfg.width << "x" << cfg.height << endl;
    if (!cfg.generate) {
        cout << "Loading map from: " << cfg.mapPath << endl;
    }

    vector<string> mapData;
    if (!loadMapData(cfg, mapData)) return 1;

    // 初始化坐标换算器与起终点
    CoordHelper helper = buildCoordHelper(mapData);

    pair<int, int> uavStart;
    pair<int, int> targetStart;
    if (!pickStartAndTarget(helper, mapData, uavStart, targetStart)) {
        cerr << "Failed to find valid start pos" << endl;
        return 1;
    }

    cout << "UAV Start: (" << uavStart.first << ", " << uavStart.second << ")" << endl;
    cout << "Target Start: (" << targetStart.first << ", " << targetStart.second << ")" << endl;

    // 初始化规划器
    trackingplanner::TrackingPlanner planner;
    Node start(helper.getCol(uavStart.first), helper.getRow(uavStart.second));
    Node goal(helper.getCol(targetStart.first), helper.getRow(targetStart.second));
    planner.init(start, goal, cfg.mapPath);

    // 模拟循环
    int steps = 0;
    pair<int, int> currentPos = uavStart;
    pair<int, int> targetPos = targetStart;
    pair<int, int> lastTargetMove = {0, 0}; // 记录上一次移动方向，用于惯性

    vector<pair<pair<int, int>, pair<int, int>>> history;
    vector<vector<pair<int, int>>> pathHistory;
    vector<vector<char>> exploredHistory;
    vector<set<int>> exploredCellsHistory;

    while (true) {
        // --- 记录当前状态 ---
        recordStep(currentPos, targetPos, planner, helper, history, pathHistory, exploredHistory, exploredCellsHistory);

        // --- UAV 移动 ---
        pair<int, int> nextPos = planner.getNextPosition();

        if (nextPos.first == GETGOAL) {
            cout << "Reached target!" << endl;
            // 记录最后一步
            history.push_back({targetPos, targetPos});
            pathHistory.push_back({});
            exploredHistory.push_back(planner.getExploredMap());
            exploredCellsHistory.push_back(planner.getExploredCells());
            break;
        }
        currentPos = nextPos;
        cout << "Step: " << steps << " UAV: (" << currentPos.first << "," << currentPos.second << ")" << endl;

        // --- 目标移动 ---
        // 用户要求：无人机速度是目标点速度的 1.2 倍 (6:5)
        // 即：每 6 步中，无人机移动 6 次，目标移动 5 次 (跳过第 6 次)
        if (steps % 6 != 0) {
             moveTarget(helper, mapData, currentPos, targetPos, lastTargetMove, planner);
        }

        steps++;
        if (steps > 1000) { // 增加最大步数限制
            cout << "Max steps reached." << endl;
            break;
        }
    }

    saveLog(mapData, history, pathHistory, exploredHistory, exploredCellsHistory, helper.width, "simulation_data.js");
    return 0;
}
