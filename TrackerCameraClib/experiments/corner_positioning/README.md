# 角点定位实验模块

## 概述

本模块实现了基于"相机-激光跟踪仪"系统的角点定位闭环控制实验，用于验证系统的整体精度和收敛性能。

## 实验原理

实验基于以下原理推导文档：
- `TrackerCameraClib/参考资料/Camera_Tracker_Calibration_Detail.md`

核心思想：
1. **每次迭代重新拟合平面**（适应曲面壁板）
2. **闭环迭代直到收敛**（激光精准打到目标角点）
3. **完整验证系统链路**（检测→计算→控制→反馈）

## 实验流程

### 准备阶段
1. 打开软件
2. 自动加载相机内参和手眼标定结果
3. 选择目标角点（下拉框）
4. 移动激光到随机位置（保证在视野内）

### 实验阶段（单次迭代）
1. **拍摄图像**
2. **检测棋盘格** → 获取目标角点像素 `p_target`
3. **检测激光红点** → 获取激光像素 `p_laser`（如果存在）
4. **计算像素偏差** → `Δp = p_target - p_laser`
5. **判断收敛** → 如果 `|Δp| < threshold`，实验成功
6. **选择4个平面点** → 在目标角点周围十字分布
7. **驱动激光测量** → 依次打到4个点并测量
8. **拟合平面** → SVD方法，获取 `n^T·X + d = 0`
9. **计算目标3D坐标** → 射线-平面交点
10. **驱动激光指向** → 指向目标角点
11. **回到步骤1**（下一次迭代）

## 文件结构

```
corner_positioning/
├── include/
│   ├── ExperimentDataTypes.h          # 数据类型定义
│   ├── LaserSpotDetector.h            # 激光红点检测器
│   ├── ChessboardDetector.h           # 棋盘格检测器
│   ├── PlaneCalibrator.h              # 平面标定器
│   └── CornerPositioningExperiment.h  # 实验主控制器
│
├── src/
│   ├── LaserSpotDetector.cpp
│   ├── ChessboardDetector.cpp
│   ├── PlaneCalibrator.cpp
│   └── CornerPositioningExperiment.cpp
│
├── ui/
│   ├── CornerPositioningWidget.ui     # UI界面（待创建）
│   ├── CornerPositioningWidget.h
│   └── CornerPositioningWidget.cpp
│
├── data/
│   ├── experiment_results/            # 实验结果JSON
│   ├── images/                        # 实验图像
│   └── logs/                          # 实验日志
│
└── README.md                          # 本文档
```

## 核心模块

### 1. LaserSpotDetector（激光红点检测）

**算法**：HSV颜色过滤 + 亮度峰值 + 质心法

**特点**：
- 亚像素精度（质心法）
- 鲁棒性强（HSV色彩空间）
- 可调参数（阈值、光斑半径等）

**配置参数**：
```cpp
Config {
    hsvRedLower1 = (0, 100, 150)
    hsvRedUpper1 = (10, 255, 255)
    hsvRedLower2 = (170, 100, 150)
    hsvRedUpper2 = (180, 255, 255)
    minBrightness = 180
    spotRadius = 10
    morphKernelSize = 3
}
```

### 2. ChessboardDetector（棋盘格检测）

**功能**：
- 复用 `CalibrationModule` 的检测功能
- 提供简化接口
- 支持角点索引访问

### 3. PlaneCalibrator（平面标定）

**功能**：
- 每次迭代重新拟合平面（适应曲面）
- SVD方法拟合平面
- 射线-平面交点计算
- 像素 → 3D坐标转换

**关键公式**：
```
平面方程: n^T·X + d = 0
射线方程: X = O + lambda·D
交点参数: lambda = -(n^T·O + d) / (n^T·D)
```

### 4. CornerPositioningExperiment（主控制器）

**功能**：
- 完整的实验流程控制
- 迭代管理和收敛判断
- 数据记录和结果保存
- 信号发射（UI更新）

**配置参数**：
```cpp
ExperimentConfig {
    targetCornerIndex = 0           // 目标角点索引
    targetCornerName = "左上角点"    // 显示名称
    pixelThreshold = 2.0            // 收敛阈值（px）
    maxIterations = 10              // 最大迭代次数
    planePointDistance = 80.0       // 平面点距离（mm）
    saveImages = true               // 保存图像
    saveDebugInfo = true            // 保存调试信息
}
```

## 实验结果

### 结果文件格式

**JSON格式** (`data/experiment_results/exp_YYYYMMDD_HHMMSS.json`)：

```json
{
  "experiment_id": "exp_20251127_143025",
  "start_time": "2025-11-27T14:30:25",
  "end_time": "2025-11-27T14:31:35",
  "total_time": 70.5,
  "success": true,
  "config": {
    "target_corner_index": 0,
    "target_corner_name": "左上角点(0,0)",
    "pixel_threshold": 2.0,
    "max_iterations": 10,
    "plane_point_distance": 80.0
  },
  "result": {
    "total_iterations": 5,
    "final_pixel_error": 1.2,
    "average_iteration_time": 14.1,
    "average_plane_rms": 0.08
  },
  "iterations": [
    {
      "iteration": 0,
      "pixel_error_norm": 15.3,
      "plane_rms": 0.07,
      "timestamp": 8.5,
      "status": "迭代成功"
    },
    ...
  ]
}
```

### 图像文件

**格式**：PNG

**命名**：`exp_YYYYMMDD_HHMMSS_iter_XXX.png`

**位置**：`data/images/`

## 验收指标

根据原理推导文档：

| 指标 | 目标值 | 说明 |
|------|--------|------|
| 相机重投影误差 | ≤ 0.5 px | 相机内参标定精度 |
| 手眼标定RMS | ≤ 0.5 mm | 手眼标定精度 |
| 平面拟合RMS | ≤ 0.5 mm | 平面拟合精度 |
| 最终像素误差 | ≤ 2 px | 闭环收敛精度 |
| 收敛迭代次数 | 3-5 次 | 收敛速度 |

## 使用方法

### 1. 编程接口

```cpp
// 创建实验对象
auto experiment = new Experiment::CornerPositioningExperiment(
    camera, tracker, calibration, parent);

// 设置配置
Experiment::ExperimentConfig config;
config.targetCornerIndex = 0;
config.pixelThreshold = 2.0f;
config.maxIterations = 10;
experiment->SetConfig(config);

// 设置手眼标定结果
experiment->SetHandEyeResult(handEyeResult);

// 连接信号
connect(experiment, &Experiment::CornerPositioningExperiment::LogMessage,
        this, &MainWindow::onLogMessage);
connect(experiment, &Experiment::CornerPositioningExperiment::IterationCompleted,
        this, &MainWindow::onIterationCompleted);
connect(experiment, &Experiment::CornerPositioningExperiment::ExperimentFinished,
        this, &MainWindow::onExperimentFinished);

// 开始实验
experiment->StartExperiment();

// 获取结果
auto result = experiment->GetResult();
```

### 2. UI界面（待实现）

见 `ui/CornerPositioningWidget.ui`

## 注意事项

1. **平面点选择**：
   - 距离：80mm（约112像素）
   - 分布：十字型（上下左右）
   - 避免：边缘、遮挡区域

2. **收敛阈值**：
   - 粗对准：5 px
   - 精对准：2 px
   - 超精对准：1 px

3. **激光检测**：
   - 确保激光亮度足够（> 180）
   - 避免环境光干扰
   - 调整曝光参数

4. **实验环境**：
   - 标定板稳定放置
   - 光照均匀
   - 避免振动

## 后续工作

- [ ] 创建UI界面（`ui/CornerPositioningWidget`）
- [ ] 集成到主窗口
- [ ] 添加实时可视化（绘制目标点、激光点、偏差向量）
- [ ] 添加实验报告生成功能
- [ ] 优化平面点选择策略（自适应距离）
- [ ] 添加闭环微调策略（Step 6公式）

## 参考文档

1. `TrackerCameraClib/参考资料/Camera_Tracker_Calibration_Detail.md`
   - 完整的原理推导
   - 数学公式
   - 验收指标

2. `TrackerCameraClib/README.md`
   - 项目整体说明

## 版本历史

- **v1.0** (2025-11-27)
  - 初始版本
  - 实现核心算法模块
  - 实现主控制器
  - 完成数据结构定义

