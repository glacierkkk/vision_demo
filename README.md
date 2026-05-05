# 3D Vision Guide System - 3D视觉引导系统

类似于海康机器人RobotPilot的3D视觉引导软件，用于机器人抓取引导、物体定位和位姿估计。

## 功能特性

### 点云处理
- **点云加载与保存**：支持PCD、PLY格式的点云文件
- **点云可视化**：基于PCL Visualizer的3D点云显示
- **点云预处理**：
  - 体素网格下采样 (Voxel Grid Downsampling)
  - 直通滤波 (Pass Through Filter)
  - 统计离群点移除 (Statistical Outlier Removal)
  - 半径离群点移除 (Radius Outlier Removal)

### 点云配准与匹配
- **ICP配准**：迭代最近点算法
- **NDT配准**：正态分布变换算法
- **特征匹配**：基于FPFH特征的RANSAC配准
- **模板匹配**：完整的模板匹配流程

### 位姿与坐标系管理
- **6D位姿表示**：位置(x,y,z) + 欧拉角(rx,ry,rz)
- **坐标系管理**：支持多坐标系定义和管理
- **仿射变换**：坐标系之间的仿射变换
- **位姿持久化**：位姿数据的JSON格式保存和加载

## 技术栈

- **开发语言**：C++17
- **GUI框架**：Qt6
- **点云库**：PCL (Point Cloud Library) 1.12+
- **计算机视觉**：OpenCV
- **线性代数**：Eigen3
- **构建系统**：CMake

## 项目结构

```
vision/
├── CMakeLists.txt          # CMake构建配置
├── README.md               # 项目说明文档
├── include/                # 头文件目录
│   ├── common.h            # 公共定义
│   ├── coordinatetransform.h  # 坐标系变换
│   ├── mainwindow.h        # 主窗口
│   ├── pointcloudprocessor.h # 点云处理
│   ├── pointcloudviewer.h  # 点云查看器
│   └── posemanager.h       # 位姿管理
├── src/                    # 源文件目录
│   ├── main.cpp            # 程序入口
│   ├── mainwindow.cpp      # 主窗口实现
│   ├── pointcloudprocessor.cpp # 点云处理实现
│   ├── pointcloudviewer.cpp # 点云查看器实现
│   ├── posemanager.cpp     # 位姿管理实现
│   └── coordinatetransform.cpp # 坐标系变换实现
└── ui/                     # UI文件目录
    └── mainwindow.ui       # 主窗口UI
```

## 编译指南

### 依赖项

确保已安装以下依赖：

- Qt6 (Core, Gui, Widgets, 3D模块)
- PCL 1.12或更高版本
- OpenCV
- Eigen3
- CMake 3.15+
- 支持C++17的编译器 (MSVC 2019+, GCC 8+, Clang 8+)

### Windows编译步骤

1. 安装vcpkg或使用预编译库：
```powershell
vcpkg install qt6:x64-windows pcl:x64-windows opencv:x64-windows eigen3:x64-windows
```

2. 使用CMake构建：
```powershell
mkdir build
cd build
cmake .. -DCMAKE_TOOLCHAIN_FILE=[vcpkg路径]/scripts/buildsystems/vcpkg.cmake
cmake --build . --config Release
```

### Linux编译步骤

1. 安装依赖：
```bash
sudo apt install qt6-base-dev libpcl-dev libopencv-dev libeigen3-dev cmake build-essential
```

2. 使用CMake构建：
```bash
mkdir build && cd build
cmake ..
make -j$(nproc)
```

## 使用说明

### 基本操作流程

1. **加载点云**：通过File菜单加载点云数据
2. **点云预处理**：使用预处理工具清理和优化点云
3. **加载模板**：加载目标物体的模板点云
4. **配准匹配**：选择合适的配准算法进行位姿估计
5. **坐标系设置**：配置相机、机器人基坐标系等
6. **保存结果**：保存配准结果和位姿数据

### 主要功能模块

#### Point Cloud标签页
- **I/O Operations**：点云和模板的加载保存
- **View**：切换显示当前点云、模板或配准结果
- **Preprocessing**：各种点云预处理功能
- **Registration**：点云配准算法

#### Pose & Coordinate标签页
- **Coordinate Systems**：管理多个坐标系
- **Transform**：设置坐标系之间的变换关系
- **Poses**：保存和管理多个6D位姿

## 核心类说明

### PointCloudProcessor
点云处理核心类，提供：
- 点云滤波和下采样
- 多种配准算法 (ICP, NDT, Feature-based)
- 模板匹配功能

### CoordinateTransform
坐标系管理类，支持：
- 多坐标系定义
- 坐标系间的仿射变换
- 点云和位姿的坐标系转换

### PoseManager
位姿管理器，提供：
- 6D位姿的保存和管理
- 位姿的组合和逆运算
- JSON格式的持久化

### PointCloudViewer
点云查看器，基于PCL Visualizer：
- 3D点云渲染
- 多点点云同时显示
- 几何元素添加（线、球、箭头等）

## 扩展开发

### 添加新的配准算法
1. 在`PointCloudProcessor`类中添加新方法
2. 在UI中添加对应的按钮和参数控件
3. 在`MainWindow`中连接信号槽

### 添加新的滤波方法
1. 在`PointCloudProcessor`中实现滤波逻辑
2. 在UI中添加参数输入界面
3. 连接到主窗口的处理流程

## 注意事项

- 确保点云数据单位一致（建议使用米）
- ICP配准需要较好的初始位姿估计
- 特征匹配适用于有明显几何特征的物体
- 大尺寸点云建议先进行下采样处理

## 许可证

本项目仅供学习和研究使用。

## 参考文献

- PCL官方文档: https://pointclouds.org/documentation/
- Qt6文档: https://doc.qt.io/qt-6/
- OpenCV文档: https://docs.opencv.org/
