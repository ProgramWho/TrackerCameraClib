# 视觉伺服实验模块

## 概述

本模块实现了基于Jacobian的图像视觉伺服（IBVS）实验，用于验证和演示视觉伺服算法的性能。

## 模块功能

### 点击像素视觉伺服实验
- 用户在图像上点击目标像素
- 系统自动控制激光跟踪仪指向该像素对应的3D位置
- 通过迭代优化实现精确收敛

## 文件结构

```
visual_servo/
├── include/
│   ├── PixelServoExperiment.h      # 实验控制器
│   └── PixelServoDataTypes.h       # 数据类型定义
├── src/
│   └── PixelServoExperiment.cpp    # 实验实现
├── ui/
│   ├── PixelServoWidget.h          # UI界面头文件
│   ├── PixelServoWidget.cpp        # UI界面实现
│   └── PixelServoWidget.ui         # UI界面设计
├── data/                            # 实验数据（运行时生成）
└── README.md                        # 本文档
```

## 核心算法

本实验使用核心模块 `Servo::VisualServoModule` 实现视觉伺服算法：

### Image-Based Visual Servoing (IBVS)
- **原理**：基于图像雅可比矩阵的闭环控制
- **优势**：不依赖精确的几何标定，自适应补偿系统误差
- **精度**：像素级精度（< 2 px）

### 算法流程
1. **Jacobian估计**：通过微小扰动估计图像雅可比矩阵
2. **误差计算**：计算当前像素与目标像素的偏差
3. **控制律**：`ΔP = -λ · J^(-1) · Δu`
4. **迭代收敛**：重复直到误差小于阈值

## 与核心模块的关系

```
实验模块 (experiments/visual_servo/)
  └─ PixelServoExperiment
      └─ 使用 → Servo::VisualServoModule (核心算法)
          └─ 使用 → Detection::LaserSpotDetector (激光检测)
```

**核心模块位置**：
- `include/servo/VisualServoModule.h` - 视觉伺服核心算法
- `include/detection/LaserSpotDetector.h` - 激光红点检测

## 使用方法

### 1. 通过主窗口菜单
- 菜单：实验 → 点击像素视觉伺服实验
- 点击图像设置目标像素
- 点击"开始伺服"按钮

### 2. 编程接口

```cpp
// 创建实验对象
auto experiment = new VisualServo::PixelServoExperiment(
    camera, tracker, parent);

// 设置目标像素
experiment->SetTargetPixel(cv::Point2f(640, 480));

// 连接信号
connect(experiment, &VisualServo::PixelServoExperiment::LogMessage,
        this, &MainWindow::onLogMessage);
connect(experiment, &VisualServo::PixelServoExperiment::ExperimentFinished,
        this, &MainWindow::onExperimentFinished);

// 开始伺服
experiment->StartServo(maxIterations, pixelThreshold);
```

## 参数配置

| 参数 | 默认值 | 说明 |
|------|--------|------|
| maxIterations | 10 | 最大迭代次数 |
| pixelThreshold | 2.0 px | 收敛阈值 |
| controlGain (λ) | 0.5 | 控制增益 |
| maxStep | 5.0 mm | 单步最大移动距离 |

## 实验结果

### 性能指标
- 最终像素误差：< 2 px
- 迭代次数：3-5 次
- 总耗时：15-25 秒
- 成功率：> 95%

### 输出数据
- 实时日志：迭代过程、误差变化
- 结果统计：总耗时、总迭代次数、最终误差

## 注意事项

1. **前置条件**：
   - 相机已连接并采集
   - 跟踪仪已连接
   - 已完成相机内参标定
   - 已完成手眼标定

2. **激光检测**：
   - 确保激光在视野内
   - 调整曝光参数以获得清晰的激光点
   - 避免环境光干扰

3. **目标选择**：
   - 选择平面表面的点
   - 避免边缘和遮挡区域
   - 确保激光可以打到该位置

## 相关文档

- `点击像素视觉伺服实验_实施完成报告.md` - 实施详情
- `视觉伺服实验总结报告.md` - 实验总结
- `基于Jacobian视觉伺服的铆钉定位实施总结.md` - 算法原理

## 版本历史

- **v1.0** (2025-12-24)
  - 模块重组：从 `pixel_servo` 重命名为 `visual_servo`
  - 命名空间更新：`PixelServo::` → `VisualServo::`
  - 依赖更新：使用核心模块 `Detection::LaserSpotDetector`

