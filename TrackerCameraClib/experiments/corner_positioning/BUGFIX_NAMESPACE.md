# 命名空间错误修复

## 问题

编译错误：`"CalibrationModule": 不是类或命名空间名称`

## 原因

错误使用了 `CalibrationModule::CalibrationModule`，正确的命名空间应该是 `Calibration::CalibrationModule`。

## 修复的文件

### 1. ChessboardDetector.h
```cpp
// 修改前
ChessboardDetector(CalibrationModule::CalibrationModule* calibration);
CalibrationModule::CalibrationModule* m_calibration;

// 修改后
ChessboardDetector(Calibration::CalibrationModule* calibration);
Calibration::CalibrationModule* m_calibration;
```

### 2. ChessboardDetector.cpp
```cpp
// 修改前
ChessboardDetector::ChessboardDetector(CalibrationModule::CalibrationModule* calibration)

// 修改后
ChessboardDetector::ChessboardDetector(Calibration::CalibrationModule* calibration)
```

### 3. CornerPositioningExperiment.h
```cpp
// 修改前
CornerPositioningExperiment(
    Hardware::CameraModule* camera,
    Hardware::TrackerModule* tracker,
    CalibrationModule::CalibrationModule* calibration,
    QObject* parent = nullptr
);
CalibrationModule::CalibrationModule* m_calibration;

// 修改后
CornerPositioningExperiment(
    Hardware::CameraModule* camera,
    Hardware::TrackerModule* tracker,
    Calibration::CalibrationModule* calibration,
    QObject* parent = nullptr
);
Calibration::CalibrationModule* m_calibration;
```

### 4. CornerPositioningExperiment.cpp
```cpp
// 修改前
CornerPositioningExperiment::CornerPositioningExperiment(
    Hardware::CameraModule* camera,
    Hardware::TrackerModule* tracker,
    CalibrationModule::CalibrationModule* calibration,
    QObject* parent)

// 修改后
CornerPositioningExperiment::CornerPositioningExperiment(
    Hardware::CameraModule* camera,
    Hardware::TrackerModule* tracker,
    Calibration::CalibrationModule* calibration,
    QObject* parent)
```

### 5. CornerPositioningWidget.h
```cpp
// 修改前
CornerPositioningWidget(
    Hardware::CameraModule* camera,
    Hardware::TrackerModule* tracker,
    CalibrationModule::CalibrationModule* calibration,
    QWidget* parent = nullptr
);
CalibrationModule::CalibrationModule* m_calibration;

// 修改后
CornerPositioningWidget(
    Hardware::CameraModule* camera,
    Hardware::TrackerModule* tracker,
    Calibration::CalibrationModule* calibration,
    QWidget* parent = nullptr
);
Calibration::CalibrationModule* m_calibration;
```

### 6. CornerPositioningWidget.cpp
```cpp
// 修改前
CornerPositioningWidget::CornerPositioningWidget(
    Hardware::CameraModule* camera,
    Hardware::TrackerModule* tracker,
    CalibrationModule::CalibrationModule* calibration,
    QWidget* parent)

// 修改后
CornerPositioningWidget::CornerPositioningWidget(
    Hardware::CameraModule* camera,
    Hardware::TrackerModule* tracker,
    Calibration::CalibrationModule* calibration,
    QWidget* parent)
```

## 验证

修复后，重新编译项目：
```
生成 → 清理解决方案
生成 → 重新生成解决方案
```

应该不再有命名空间相关的编译错误。

## 状态

✅ 已修复所有6个文件中的命名空间错误

