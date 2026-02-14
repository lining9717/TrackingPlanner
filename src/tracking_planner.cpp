#include "tracking_planner.h"

trackingplanner::TrackingPlanner::TrackingPlanner() : width(0), height(0) {}
trackingplanner::TrackingPlanner::~TrackingPlanner() {}

void trackingplanner::TrackingPlanner::init(const Node &nstart, const Node &ngoal, const std::string &map_file_path)
{
    std::ifstream map_file(map_file_path);
    std::string input;

    while (map_file >> input)
    {
        lab.push_back(input);
        width = std::max(width, (int)input.size());
    }
    height = lab.size();

    x_bias = width / 2;
    y_bias = height / 2;

    // 保存真实地图
    true_map = lab;

    // 初始化探索地图，全部标记为未知
    explored_map.resize(width * height, '?');

    // 初始化访问计数
    visit_count.resize(width * height, 0);

    // 将 lab 初始化为全未知（算法使用的地图）
    for (int i = 0; i < height; ++i)
    {
        for (int j = 0; j < width; ++j)
        {
            lab[i][j] = '?';
        }
    }

    // 初始化图结构（初始为空，随着探索逐步构建）
    graph.resize(width * height);
    map_size = width * height;
    start = width * nstart.second + nstart.first;
    goal = width * ngoal.second + ngoal.first;

    // 探索起点周围的视野
    int start_x = getXFromCol(nstart.first);
    int start_y = getYFromRow(nstart.second);
    exploreVision(start_x, start_y);

    last_start = -1;
    rhs.resize(map_size, INF);
    g.resize(map_size, INF);
    parents.resize(map_size, -1);
    g[start] = 0;
    OPEN.insert(SetElem(start, getFvalue(start)));
}

int trackingplanner::TrackingPlanner::getIndex(int x, int y)
{
    return (x * width + y);
}

int trackingplanner::TrackingPlanner::getHeruestic(int x, int y)
{
    int x_x = x / width;
    int x_y = x % width;
    int y_x = y / width;
    int y_y = y % width;
    return (abs(x_x - y_x) + abs(x_y - y_y));
}

double trackingplanner::TrackingPlanner::getFvalue(int i)
{
    return std::min((double)INF, g[i] + eps * getHeruestic(i, goal));
}

bool trackingplanner::TrackingPlanner::improvePath()
{
    //OPEN size不为0 并且fvalue（goal）> OPEN中的最小fvalue
    while (OPEN.size() and getFvalue(goal) > getFvalue(OPEN.begin()->id))
    {
        SetElem s = *OPEN.begin(); //取出OPEN中最小的fvale节点（迭代器）存到CLOSE中
        CLOSED.insert(s);
        OPEN.erase(OPEN.begin()); // 删除OPEN中最小值

        rhs[s.id] = g[s.id];
        for (auto new_s : graph[s.id]) //访问当前节点s的邻居
        {
            //s和new_s相邻，所以距离为1
            if (g[new_s] > rhs[s.id] + 1)
            {
                parents[new_s] = s.id; //new_s的父节点为s
                auto next = SetElem(new_s, getFvalue(new_s));
                if (CLOSED.find(next) == CLOSED.end()) //若new_s不在CLOSE中
                {
                    OPEN.erase(next);         //删除OPEN中的new_s,确保不在OPEN中，若存在则删除
                    g[new_s] = rhs[s.id] + 1; //更新g[new_s]
                    if (INCONS.find(next) == INCONS.end())
                    {
                        //第一次发现new_s，INCONS和CLSOE中都没有new_s才加入到OPEN中
                        OPEN.insert(SetElem(new_s, getFvalue(new_s)));
                    }
                    else
                    {
                        INCONS.erase(next);
                        INCONS.insert(SetElem(new_s, getFvalue(new_s)));
                    }
                }
                else
                {
                    CLOSED.erase(SetElem(new_s, getFvalue(new_s)));
                    g[new_s] = rhs[s.id] + 1;
                    INCONS.insert(SetElem(new_s, getFvalue(new_s)));
                }
            }
        }
    }
    if (g[goal] == INF)
        return false;
    return true;
}

void trackingplanner::TrackingPlanner::updateFvalues(std::set<SetElem> &s)
{
    std::set<SetElem> save;
    for (const auto &i : s)
        save.insert(SetElem(i.id, getFvalue(i.id)));
    s = save;
}

bool trackingplanner::TrackingPlanner::computePath()
{
    while (true)
    {
        auto result = improvePath();
        if (result == false)
            return false;
        if (eps == 1)
            return true;

        //将INCONS中所有元素加入到OPEN中
        OPEN.insert(INCONS.begin(), INCONS.end());
        INCONS.clear();
        CLOSED.clear();
        eps = fmax(1, eps - step);
        updateFvalues(OPEN);
    }
}

void trackingplanner::TrackingPlanner::step1()
{
    if (g[start] != rhs[start])
    {
        OPEN.erase(SetElem(start, getFvalue(start)));
        INCONS.erase(SetElem(start, getFvalue(start)));
        g[start] = rhs[start];
    }
}

void trackingplanner::TrackingPlanner::dfsDelete(int current)
{
    INCONS.erase(SetElem(current, getFvalue(current)));
    OPEN.erase(SetElem(current, getFvalue(current)));
    rhs[current] = INF;
    g[current] = INF;
    parents[current] = -1;
    DELETED.insert(current);
    for (auto i : graph[current])
    {
        if (parents[i] == current)
            dfsDelete(i);
    }
}

void trackingplanner::TrackingPlanner::step2()
{
    if (start != last_start)
    {
        parents[start] = -1;
        dfsDelete(last_start);
    }
}

void trackingplanner::TrackingPlanner::step3()
{
    for (auto i : DELETED)
    {
        for (auto j : graph[i])
        {
            if (g[i] > rhs[j] + 1)
            {
                g[i] = rhs[j] + 1;
                parents[i] = j;
            }
        }
        if (g[i] != INF)
        {
            OPEN.insert(SetElem(i, getFvalue(i)));
        }
    }
    updateFvalues(INCONS);
    OPEN.insert(INCONS.begin(), INCONS.end());
    CLOSED.clear();
    INCONS.clear();
    DELETED.clear();
}

void trackingplanner::TrackingPlanner::step4()
{
    if (OPEN.empty())
    {
        eps = fmax(eps - step, 1);
    }
    else
    {
        if (getFvalue(goal) > OPEN.begin()->fvalue)
            eps = eps_max;
        else
            eps = fmax(eps - step, 1);
    }

    updateFvalues(OPEN);
}

void trackingplanner::TrackingPlanner::getCurentPath()
{
    path.clear();
    int current = goal;
    path.push_back(goal);
    // 防止死循环和越界：增加步数限制，检查 parent 是否有效
    int max_steps = map_size; 
    while (current != start && max_steps-- > 0)
    {
        int p = parents[current];
        if (p == -1) {
            // 路径断裂
            break;
        }
        current = p;
        path.push_back(current);
    }
    path_len = path.size();
}

int trackingplanner::TrackingPlanner::sum(std::vector<int> &v)
{
    int summ = 0;
    for (auto i : v)
        summ += i;
    return summ;
}

void trackingplanner::TrackingPlanner::resetSearchState()
{
    OPEN.clear();
    CLOSED.clear();
    INCONS.clear();
    DELETED.clear();
    rhs.assign(map_size, INF);
    g.assign(map_size, INF);
    parents.assign(map_size, -1);
    last_start = -1;
    eps = eps_max;
    old_goal = INF;
    g[start] = 0;
    OPEN.insert(SetElem(start, getFvalue(start)));
}

std::pair<int, int> trackingplanner::TrackingPlanner::getNextPosition()
{
    if (start == goal)
        return {GETGOAL, GETGOAL};

    bool path_valid = path.size() >= 2 && path.back() == start;
    auto build_path = [&]() -> bool {
        if (computePath() == false)
            return false;
        getCurentPath();
        return path.size() >= 2 && path.back() == start;
    };

    if (old_goal == goal && path_valid)
    {
        start = *(path.rbegin() + 1);
        path.pop_back();

        // 探索新位置的视野范围
        int new_x = getXFromCol(start % width);
        int new_y = getYFromRow(start / width);
        exploreVision(new_x, new_y);

        // 重新获取完整路径，确保path始终是从当前位置到目标的完整路径
        getCurentPath();

        return {new_x, new_y};
    }

    bool path_ready = false;
    if (old_goal == goal && !path_valid)
    {
        if (!build_path())
        {
            resetSearchState();
            if (!build_path())
            {
                // 找不到路径，使用探索模式朝目标方向移动
                std::cout << "No path found, exploring towards goal..." << std::endl;
                return exploreTowardsGoal();
            }
        }
        path_ready = true;
    }

    if (!path_ready)
    {
        if (!build_path())
        {
            resetSearchState();
            if (!build_path())
            {
                // 找不到路径，使用探索模式朝目标方向移动
                std::cout << "No path found, exploring towards goal..." << std::endl;
                return exploreTowardsGoal();
            }
        }
    }

    last_start = start;
    start = *(path.rbegin() + 1);
    old_goal = goal;
    path.pop_back();

    if (start == goal)
    {
        std::cout << "Get target!" << std::endl;
        return {GETGOAL, GETGOAL};
    }

    // 探索新位置的视野范围
    int new_x = getXFromCol(start % width);
    int new_y = getYFromRow(start / width);
    exploreVision(new_x, new_y);

    updateFvalues(OPEN);
    step1();
    step2();
    step3();
    step4();
    return {new_x, new_y};
}

void trackingplanner::TrackingPlanner::updateNextTarget(int x, int y)
{
    goal = getRowFromCoordinate(y) * width + getColFromCoordinate(x);
}

std::string trackingplanner::TrackingPlanner::getPlannerName()
{
    return "Tracking-D*Lite";
}

int trackingplanner::TrackingPlanner::getXFromCol(int col)
{
    return col - x_bias;
}
int trackingplanner::TrackingPlanner::getYFromRow(int row)
{
    return y_bias - row;
}

int trackingplanner::TrackingPlanner::getColFromCoordinate(int x)
{
    if (x + x_bias < 0 or x + x_bias >= width)
        printf("[ERROR] X out of bound\n");
    return x + x_bias;
}
int trackingplanner::TrackingPlanner::getRowFromCoordinate(int y)
{
    if (y_bias - y < 0 or y_bias - y >= height)
        printf("[ERROR] Y out of bound\n");
    return y_bias - y;
}

// 判断某个位置是否在视野范围内（使用曼哈顿距离）
bool trackingplanner::TrackingPlanner::isInVision(int x, int y, int center_x, int center_y) const
{
    int dist = abs(x - center_x) + abs(y - center_y);
    return dist <= VISION_RANGE;
}

// 探索当前位置视野范围内的地图
void trackingplanner::TrackingPlanner::exploreVision(int current_x, int current_y)
{
    int center_col = getColFromCoordinate(current_x);
    int center_row = getRowFromCoordinate(current_y);

    std::vector<int> newly_explored_cells; // 记录新探索的格子

    // 遍历视野范围内的所有格子
    for (int row = 0; row < height; ++row)
    {
        for (int col = 0; col < width; ++col)
        {
            int x = getXFromCol(col);
            int y = getYFromRow(row);

            // 检查是否在视野范围内
            if (isInVision(x, y, current_x, current_y))
            {
                int idx = row * width + col;

                // 如果这个格子还未被探索过
                if (explored_map[idx] == '?')
                {
                    // 更新探索地图
                    explored_map[idx] = true_map[row][col];
                    explored_cells.insert(idx);
                    newly_explored_cells.push_back(idx);

                    // 更新 lab（算法使用的地图）
                    lab[row][col] = true_map[row][col];
                }
            }
        }
    }

    // 对于所有新探索的格子，更新图结构
    for (int idx : newly_explored_cells)
    {
        int row = idx / width;
        int col = idx % width;

        // 如果是可通行格子，建立与相邻已探索可通行格子的连接
        if (lab[row][col] == '.')
        {
            for (const auto &it : NEIGHTBORS)
            {
                int new_row = row + it.first;
                int new_col = col + it.second;

                if (new_row >= 0 && new_row < height && new_col >= 0 && new_col < width)
                {
                    int neighbor_idx = new_row * width + new_col;

                    // 只有当邻居也是已探索的可通行格子时，才建立连接
                    if (explored_map[neighbor_idx] == '.')
                    {
                        // 双向连接
                        graph[idx].push_back(neighbor_idx);
                        graph[neighbor_idx].push_back(idx);
                    }
                }
            }
        }
    }
}

// 更新局部地图中某个格子的信息（当发现新障碍物时）
void trackingplanner::TrackingPlanner::updateLocalMap(int grid_idx)
{
    int row = grid_idx / width;
    int col = grid_idx % width;

    if (row >= 0 && row < height && col >= 0 && col < width)
    {
        explored_map[grid_idx] = true_map[row][col];
        explored_cells.insert(grid_idx);
        lab[row][col] = true_map[row][col];
    }
}

// 当找不到路径时，朝目标方向探索移动
std::pair<int, int> trackingplanner::TrackingPlanner::exploreTowardsGoal()
{
    int current_x = getXFromCol(start % width);
    int current_y = getYFromRow(start / width);
    int goal_x = getXFromCol(goal % width);
    int goal_y = getYFromRow(goal / width);

    // 尝试所有可能的移动方向，使用综合评分
    std::vector<std::pair<std::pair<int, int>, double>> moves_with_score;

    // 四个方向
    std::vector<std::pair<int, int>> all_moves = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};

    for (const auto& move : all_moves) {
        int next_x = current_x + move.first;
        int next_y = current_y + move.second;

        int next_col = getColFromCoordinate(next_x);
        int next_row = getRowFromCoordinate(next_y);

        // 检查边界
        if (next_row >= 0 && next_row < height && next_col >= 0 && next_col < width) {
            int next_idx = next_row * width + next_col;

            // 如果是已知的可通行格子，或者是未知格子
            if (explored_map[next_idx] == '.' || explored_map[next_idx] == '?') {
                // 计算综合评分
                double score = 0.0;

                // 1. 到目标的距离（越近越好）
                int dist_to_goal = abs(next_x - goal_x) + abs(next_y - goal_y);
                score -= dist_to_goal * 10.0;  // 距离权重最高

                // 2. 访问次数惩罚（访问越少越好）
                score -= visit_count[next_idx] * 50.0;  // 重度惩罚重复访问

                // 3. 未知区域奖励
                if (explored_map[next_idx] == '?') {
                    score += 30.0;  // 鼓励探索未知区域
                }

                // 4. 周围未知格子数量（探索潜力）
                int unknown_neighbors = 0;
                for (const auto& neighbor_move : all_moves) {
                    int neighbor_x = next_x + neighbor_move.first;
                    int neighbor_y = next_y + neighbor_move.second;
                    int neighbor_col = getColFromCoordinate(neighbor_x);
                    int neighbor_row = getRowFromCoordinate(neighbor_y);

                    if (neighbor_row >= 0 && neighbor_row < height &&
                        neighbor_col >= 0 && neighbor_col < width) {
                        int neighbor_idx = neighbor_row * width + neighbor_col;
                        if (explored_map[neighbor_idx] == '?') {
                            unknown_neighbors++;
                        }
                    }
                }
                score += unknown_neighbors * 5.0;  // 周围未知区域多的位置更有价值

                moves_with_score.push_back({{move.first, move.second}, score});
            }
        }
    }

    // 如果没有可行的移动
    if (moves_with_score.empty()) {
        std::cout << "All directions blocked, staying in place." << std::endl;
        // 清空路径
        path.clear();
        path.push_back(start);
        path_len = 1;
        return {current_x, current_y};
    }

    // 按评分排序，选择最佳方向
    std::sort(moves_with_score.begin(), moves_with_score.end(),
              [](const std::pair<std::pair<int, int>, double>& a,
                 const std::pair<std::pair<int, int>, double>& b) {
                  return a.second > b.second;  // 分数高的优先
              });

    // 尝试评分最高的几个方向
    for (const auto& move_score : moves_with_score) {
        const auto& move = move_score.first;
        int next_x = current_x + move.first;
        int next_y = current_y + move.second;

        int next_col = getColFromCoordinate(next_x);
        int next_row = getRowFromCoordinate(next_y);
        int next_idx = next_row * width + next_col;

        // 如果是未知格子，先探索
        if (explored_map[next_idx] == '?') {
            // 临时探索这个位置（不移动，只看看）
            if (isInVision(next_x, next_y, current_x, current_y)) {
                // 在视野内，可以直接看到
                explored_map[next_idx] = true_map[next_row][next_col];
                explored_cells.insert(next_idx);
                lab[next_row][next_col] = true_map[next_row][next_col];

                // 如果发现是障碍物，继续尝试下一个方向
                if (explored_map[next_idx] == '#') {
                    continue;
                }
            }
            // 如果不在视野内，假设可通行（冒险探索）
        }

        // 如果是可通行格子（或假设可通行的未知格子）
        if (explored_map[next_idx] != '#') {
            // 移动到这个位置
            last_start = start;
            start = next_idx;

            // 增加访问计数
            visit_count[next_idx]++;

            exploreVision(next_x, next_y);

            // 更新图结构
            if (explored_map[next_idx] == '.') {
                // 确保图连接已建立
                for (const auto &it : NEIGHTBORS)
                {
                    int neighbor_row = next_row + it.first;
                    int neighbor_col = next_col + it.second;

                    if (neighbor_row >= 0 && neighbor_row < height &&
                        neighbor_col >= 0 && neighbor_col < width)
                    {
                        int neighbor_idx = neighbor_row * width + neighbor_col;
                        if (explored_map[neighbor_idx] == '.')
                        {
                            // 检查是否已经有连接
                            bool has_connection = false;
                            for (int conn : graph[next_idx]) {
                                if (conn == neighbor_idx) {
                                    has_connection = true;
                                    break;
                                }
                            }
                            if (!has_connection) {
                                graph[next_idx].push_back(neighbor_idx);
                                graph[neighbor_idx].push_back(next_idx);
                            }
                        }
                    }
                }
            }

            // 更新路径向量，显示探索方向（用于可视化）
            // 在已探索区域内绕过障碍物，在未知区域使用直线投影
            path.clear();
            path.push_back(start);  // 当前位置

            // 计算到目标的曼哈顿距离
            int dist_to_goal = abs(goal_x - current_x) + abs(goal_y - current_y);

            int proj_x = current_x;  // 从当前位置开始投影
            int proj_y = current_y;

            // 投影路径：在已探索区域避开障碍物，在未知区域直线投影
            for (int i = 0; i < dist_to_goal + 5; ++i) {
                // 计算朝向目标的方向
                int dx = (goal_x > proj_x) ? 1 : ((goal_x < proj_x) ? -1 : 0);
                int dy = (goal_y > proj_y) ? 1 : ((goal_y < proj_y) ? -1 : 0);

                if (dx == 0 && dy == 0) break;  // 已经到达目标位置

                // 尝试两个可能的移动方向（优先距离更远的方向）
                std::vector<std::pair<int, int>> try_moves;
                if (abs(goal_x - proj_x) >= abs(goal_y - proj_y)) {
                    if (dx != 0) try_moves.push_back({dx, 0});
                    if (dy != 0) try_moves.push_back({0, dy});
                } else {
                    if (dy != 0) try_moves.push_back({0, dy});
                    if (dx != 0) try_moves.push_back({dx, 0});
                }

                bool moved = false;
                for (const auto& move : try_moves) {
                    int next_x = proj_x + move.first;
                    int next_y = proj_y + move.second;

                    // 检查边界
                    if (next_x + x_bias >= 0 && next_x + x_bias < width &&
                        y_bias - next_y >= 0 && y_bias - next_y < height) {
                        int next_col = next_x + x_bias;
                        int next_row = y_bias - next_y;
                        int next_idx = next_row * width + next_col;

                        // 如果是已探索的障碍物，尝试下一个方向
                        if (explored_map[next_idx] == '#') {
                            continue;
                        }

                        // 可以移动（可通行或未知区域）
                        proj_x = next_x;
                        proj_y = next_y;
                        path.push_back(next_idx);
                        moved = true;

                        // 如果到达目标，停止
                        if (next_idx == goal) {
                            i = dist_to_goal + 10;  // 强制退出循环
                        }
                        break;
                    }
                }

                // 如果两个方向都被阻挡
                if (!moved) {
                    // 选择主方向（距离更远的方向）
                    int next_x = proj_x;
                    int next_y = proj_y;

                    if (abs(goal_x - proj_x) >= abs(goal_y - proj_y) && dx != 0) {
                        next_x += dx;
                    } else if (dy != 0) {
                        next_y += dy;
                    } else if (dx != 0) {
                        next_x += dx;
                    }

                    // 检查边界
                    if (next_x + x_bias >= 0 && next_x + x_bias < width &&
                        y_bias - next_y >= 0 && y_bias - next_y < height) {
                        int next_col = next_x + x_bias;
                        int next_row = y_bias - next_y;
                        int next_idx = next_row * width + next_col;

                        // 判断是否在视野范围内
                        bool in_vision = isInVision(next_x, next_y, current_x, current_y);

                        // 如果是已知障碍物
                        if (explored_map[next_idx] == '#') {
                            // 只有在视野范围内才严格避开障碍物
                            // 在视野范围外，允许穿过障碍物继续投影到目标
                            if (in_vision) {
                                break;  // 视野内遇到障碍物，停止投影
                            }
                            // 视野外的障碍物，继续投影（穿过）
                        }

                        // 继续投影
                        proj_x = next_x;
                        proj_y = next_y;
                        path.push_back(next_idx);

                        // 如果到达目标，停止
                        if (next_idx == goal) {
                            break;
                        }
                    } else {
                        break;  // 超出边界停止
                    }
                }
            }

            path_len = path.size();

            return {next_x, next_y};
        }
    }

    // 如果所有方向都被阻挡，保持原地
    std::cout << "All directions blocked, staying in place." << std::endl;
    // 清空路径
    path.clear();
    path.push_back(start);
    path_len = 1;
    return {current_x, current_y};
}
