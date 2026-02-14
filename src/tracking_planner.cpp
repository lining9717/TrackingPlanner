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

    // 初始化图结构（基于真实地图，但算法只能使用已探索部分）
    graph.resize(width * height);
    map_size = width * height;
    start = width * nstart.second + nstart.first;
    goal = width * ngoal.second + ngoal.first;

    // 构建完整的图结构（用于内部，但只在探索后才能使用）
    for (int i = 0; i < height; ++i)
    {
        for (int j = 0; j < width; ++j)
        {
            if (true_map[i][j] != '.')
                continue;
            int i_new, j_new;
            for (const auto &it : NEIGHTBORS)
            {
                i_new = i + it.first;
                j_new = j + it.second;
                if (i_new > -1 and i_new < height and j_new > -1 and j_new < width)
                {
                    if (true_map[i_new][j_new] == '.')
                    {
                        graph[getIndex(i, j)].push_back(getIndex(i_new, j_new));
                    }
                }
            }
        }
    }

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
                std::cout << "No path found or path broken." << std::endl;
                return {getXFromCol(start % width), getYFromRow(start / width)};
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
                std::cout << "No path found or path broken." << std::endl;
                return {getXFromCol(start % width), getYFromRow(start / width)};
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

                    // 如果发现了新的可通行区域，更新lab（算法使用的地图）
                    if (true_map[row][col] == '.')
                    {
                        lab[row][col] = '.';
                    }
                    else
                    {
                        lab[row][col] = '#';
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
