# TrackerCameraClib - 相机+激光跟踪仪组合系统标定

## 项目简介

本项目用于实现"相机 + 激光跟踪仪组合系统"的标定与精准定位，主要功能包括：
- 相机内参标定
- 手眼标定（求解相机到跟踪仪的变换矩阵）
- 红圈与铆钉圆心识别
- 激光精准定位与迭代优化

## 开发环境

- **IDE**: Visual Studio 2019
- **Qt**: Qt 5.x (通过VS Qt插件)
- **OpenCV**: 4.4.0 (已安装在 `D:\02_Professional\03_Library\opencv`)
- **海康威视SDK**: V4.6.1
  - Win64路径: `C:\Program Files (x86)\Common Files\MVS\Runtime\Win64_x64`
  - Win32路径: `C:\Program Files (x86)\Common Files\MVS\Runtime\Win32_i86`
- **编译器**: MSVC 2019 (vc15/vc16)

## Visual Studio 2019 项目配置步骤

### 1. 创建Qt GUI Application项目

1. 打开Visual Studio 2019
2. 文件 → 新建 → 项目
3. 选择"Qt GUI Application"
4. 项目名称: `TrackerCameraClib`
5. 位置: `D:\05_Code\VS2019\Qt\25\TrackerCameraClib\`
6. 点击创建

**注意：项目已经创建在当前目录，可以直接打开 `TrackerCameraClib.vcxproj` 文件。**

**✅ OpenCV配置已自动添加到项目文件中！**

### 2. 配置项目属性

#### 2.1 配置OpenCV（已完成）

以下配置已自动添加到 `TrackerCameraClib.vcxproj` 文件中：

**包含目录**:
```
D:\02_Professional\03_Library\opencv\build\include
$(ProjectDir)include
```

**库目录**:
```
D:\02_Professional\03_Library\opencv\build\x64\vc15\lib
```

**附加依赖项**:
- Debug配置: `opencv_world440d.lib`
- Release配置: `opencv_world440.lib`

#### 2.2 配置海康威视SDK

**包含目录** (C/C++ → 常规 → 附加包含目录):
```
C:\Program Files (x86)\MVS\Development\Includes
```

**库目录** (链接器 → 常规 → 附加库目录):
```
C:\Program Files (x86)\Common Files\MVS\Runtime\Win64_x64
```

**附加依赖项** (链接器 → 输入 → 附加依赖项):
```
MvCameraControl.lib
```

**注意**: 海康SDK的具体包含路径可能需要根据实际安装情况调整。

#### 2.3 配置C++标准

**C/C++ → 语言 → C++语言标准**:
```
ISO C++11 标准 (/std:c++11)
```

#### 2.4 配置运行时库

**C/C++ → 代码生成 → 运行时库**:
- Debug: 多线程调试 DLL (/MDd)
- Release: 多线程 DLL (/MD)

### 3. 添加现有文件到项目

将以下目录和文件添加到项目:
- `include/` - 所有头文件
- `src/` - 所有源文件
- `ui/` - Qt UI文件

### 4. 设置输出目录

**常规 → 输出目录**:
```
$(SolutionDir)bin\$(Platform)\$(Configuration)\
```

**常规 → 中间目录**:
```
$(SolutionDir)obj\$(Platform)\$(Configuration)\
```

## 项目目录结构

```
TrackerCameraClib/
├── include/                    # 头文件
│   ├── common/                # 公共类型定义
│   │   └── DataTypes.h       # 数据结构定义
│   ├── calibration/           # 标定模块
│   ├── hardware/              # 硬件接口
│   ├── detection/             # 检测模块
│   ├── positioning/           # 定位模块
│   └── control/               # 控制模块
├── src/                       # 源文件
│   ├── main.cpp              # 程序入口
│   ├── common/
│   ├── calibration/
│   ├── hardware/
│   ├── detection/
│   ├── positioning/
│   └── control/
├── ui/                        # Qt界面文件
├── data/                      # 数据目录
│   ├── calibration/          # 标定数据
│   │   ├── images/          # 标定图像
│   │   ├── camera_params/   # 相机内参
│   │   └── hand_eye_results/ # 手眼标定结果
│   └── measurement/          # 测量数据
├── models/                    # 深度学习模型
├── third_party/              # 第三方库
└── 参考资料/                  # 参考文档
    ├── 全自动全机水平测量.md
    ├── RPCInterface.h
    ├── RpcUtil.hpp
    └── C++/                  # 海康SDK示例代码
```

## 编译和运行

### 编译步骤

1. 在Visual Studio中打开解决方案
2. 选择配置（Debug或Release）
3. 选择平台（x64）
4. 生成 → 生成解决方案 (Ctrl+Shift+B)

### 运行步骤

1. 确保OpenCV DLL在系统PATH中，或将 `opencv_world440.dll` 复制到输出目录
2. 确保海康SDK DLL可访问
3. 调试 → 开始执行(不调试) (Ctrl+F5)

## 开发阶段

### 阶段1: 系统标定 (当前阶段)
- [x] 项目框架搭建
- [x] 数据类型定义
- [ ] 相机模块开发
- [ ] 标定板定义模块
- [ ] 相机标定模块
- [ ] 跟踪仪模块
- [ ] 手眼标定模块

### 阶段2: 检测与定位 (后续)
- [ ] 红圈检测(YOLO)
- [ ] 铆钉圆检测
- [ ] 激光光斑检测
- [ ] 偏差计算
- [ ] 激光控制

## 关键技术参数

### 棋盘格参数
- 格子数: 43列 × 35行
- 内角点数: 42 × 34
- 格子边长: 35mm
- 白边: 上下8mm, 左右10.5mm

### 靶球参数
- 靶球半径: 19.05mm
- 球座半径: 21mm
- 球心偏置值: 25.4mm
- 靶座凹陷: 11mm

### 靶球坐标 (相对于棋盘格第一个角点)
1. (10.5, -29, 14.4) mm
2. (1494.5, -29, 14.4) mm
3. (-31.5, 1134, 14.4) mm
4. (1536.5, 1134, 14.4) mm

### 精度要求
- 标定精度: ≤ 0.5mm
- 最终测量定位精度: 0.1mm

## 编译和测试

### 第一步：验证项目配置

1. 在Visual Studio 2019中打开 `TrackerCameraClib.sln`
2. 确认配置为 **Debug | x64**
3. 查看项目属性，验证OpenCV路径配置正确

### 第二步：编译项目

1. 右键点击项目 → 生成
2. 检查输出窗口是否有编译错误
3. 如果成功，将生成可执行文件

### 第三步：配置运行环境

需要将以下DLL复制到可执行文件所在目录（或添加到系统PATH）：

**OpenCV DLL**:
```
D:\02_Professional\03_Library\opencv\build\x64\vc15\bin\opencv_world440d.dll (Debug)
D:\02_Professional\03_Library\opencv\build\x64\vc15\bin\opencv_world440.dll (Release)
```

**海康SDK DLL**:
```
C:\Program Files (x86)\Common Files\MVS\Runtime\Win64_x64\MvCameraControl.dll
```

### 第四步：运行测试

1. 按F5或Ctrl+F5运行程序
2. 程序应该显示主窗口标题："TrackerCameraClib - 相机+跟踪仪标定系统"
3. 查看调试输出窗口，应该看到：
   ```
   OpenCV Version: 4.4.0
   Chessboard rows: 34 , cols: 42
   ```

### 常见编译错误及解决方案

1. **找不到opencv2/opencv.hpp**
   - 检查项目属性中的包含目录路径是否正确
   - 确认OpenCV已正确安装在 `D:\02_Professional\03_Library\opencv`

2. **无法解析的外部符号 (OpenCV)**
   - 检查库目录路径是否正确
   - 确认附加依赖项中的库文件名正确（Debug用`opencv_world440d.lib`）

3. **找不到opencv_world440d.dll**
   - 将DLL复制到exe所在目录
   - 或将DLL所在目录添加到系统环境变量PATH中

4. **Qt相关错误**
   - 确认已安装Qt Visual Studio Tools插件
   - 确认Qt版本配置正确（Qt 5.15.2_msvc2019_64）

## 已实现的模块

### ✅ 核心模块（已完成）

1. **CameraModule** - 海康相机控制
   - 设备枚举、连接管理
   - 图像采集、参数设置
   - 格式转换（海康 → OpenCV）

2. **CalibrationModule** - 相机内参标定
   - 棋盘格角点检测
   - 内参标定（cv::calibrateCamera）
   - PnP位姿估计（cv::solvePnP）

3. **HandEyeCalibration** - 手眼标定
   - AX=XB求解
   - 支持5种标定方法
   - 结果验证和误差分析

4. **DataManager** - 数据管理
   - 标定数据保存/加载
   - YAML格式存储

### ⏳ 待实现模块

1. **TrackerModule** - 跟踪仪RPC接口封装（等待用户指导）
2. **GUI界面** - 标定流程图形界面
3. **可视化** - 结果展示和验证

详细进度请查看：`项目实施进度.md`

## 快速使用（示例代码）

```cpp
// 1. 相机内参标定
CameraModule camera;
camera.OpenDevice(0);
camera.StartGrabbing();

CalibrationModule calib;
calib.SetChessboardConfig(config);

for (int i = 0; i < 20; i++) {
    cv::Mat image = camera.GrabFrame();
    calib.AddCalibrationImage(image);
}

auto intrinsics = calib.CalibrateCamera();
DataManager::SaveCameraIntrinsics(intrinsics, "camera_params.yml");

// 2. 手眼标定
HandEyeCalibration handEye;
// ... 采集数据对 ...
auto result = handEye.CalibrateHandEye();
DataManager::SaveHandEyeResult(result, "hand_eye_result.yml");
```

## 参考资料

详细的技术方案和原理说明请参考:
- `参考资料/全自动全机水平测量.md`
- `项目实施进度.md` - 实施进度和使用示例
- `项目配置状态.md` - 项目配置详情

## 联系方式

如有问题请联系项目负责人。

