# Tracking-D*Lite算法实现

未知空间中对动态目标的追踪算法 Tracking-D*Lite，支持视野限制和实时建图。

本项目在 Windows 上通过 MinGW 编译运行，并提供可视化回放与模拟数据生成。

## 核心特性

- **视野限制系统**：无人机只能感知周围 15 格范围内的环境（曼哈顿距离）
- **实时建图**：随着无人机移动逐步探索和构建地图
- **动态目标追踪**：使用 Tracking-D*Lite 算法追踪移动目标
- **可视化回放**：在浏览器中查看追踪过程、视野范围和建图过程

## 前置条件

1. 安装 MinGW-w64（建议通过 MSYS2 或 https://winlibs.com/）。
2. 确保 `g++` 已加入 PATH。
3. 安装 Python 3（用于本地可视化服务）。

## 编译

在项目根目录执行：

```cmd
g++ -std=c++11 -Iinclude src/main.cpp src/tracking_planner.cpp -o tracking_planner.exe
```

## 命令行运行

执行默认模拟并生成 `simulation_data.js`：

```cmd
.\tracking_planner.exe
```

可选参数：

```cmd
.\tracking_planner.exe <width> <height> [map_path]
```

- `<width> <height>`：地图尺寸（范围会自动裁剪到 20–500）。
- `[map_path]`：提供第三个参数时，将读取指定地图文件且不重新生成随机地图。

输出文件：

- `maps/random_map.txt`：随机生成的地图
- `simulation_data.js`：前端播放所需的模拟数据

## 可视化回放

启动本地服务：

```cmd
python server.py
```

浏览器访问：

```
http://localhost:8888/
```

### 可视化界面说明

- **灰色区域**：未探索的区域
- **蓝色虚线圈**：无人机当前的视野范围（15 格曼哈顿距离）
- **蓝色圆点**：无人机位置
- **红色圆点**：目标位置
- **黄色路径**：规划的追踪路径
- **黑色方块**：已探索的障碍物

### 操作说明

- **Play/Pause**：播放/暂停追踪过程
- **Reset**：重置到第一帧
- **Prev Step / Next Step**：逐帧查看建图过程
- **Generate Map**：生成新的随机地图并重新运行模拟

点击 "Generate Map" 会调用 `/run_simulation` 生成新地图与 `simulation_data.js`，并自动刷新回放数据。

## 算法说明

### 视野限制

无人机的视野范围在 [configuration.h](include/configuration.h) 中设置：

```cpp
const int VISION_RANGE = 15; // 无人机视野半径（曼哈顿距离）
```

### 建图过程

1. 初始时，除了起点周围的视野范围，整个地图都是未知的（灰色）
2. 无人机每移动一步，会探索新位置周围 15 格范围内的环境
3. 已探索区域会显示真实的地形（障碍物或自由空间）
4. 路径规划算法只能基于已探索的地图信息进行规划

### 追踪策略

- 无人机速度是目标速度的 1.2 倍（6:5 比例）
- 目标会尝试远离无人机并避开地图边缘
- 使用 Tracking-D*Lite 算法进行动态路径规划

![效果图](Pic/动画2.gif)
