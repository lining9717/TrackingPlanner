# Tracking-D*Lite算法实现

未知空间中对动态目标的追踪算法Tracking-D*Lite

本项目在 Windows 上通过 MinGW 编译运行，并提供可视化回放与模拟数据生成。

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

点击 “Generate Map” 会调用 `/run_simulation` 生成新地图与 `simulation_data.js`，并自动刷新回放数据。

![效果图](Pic/动画.gif)
