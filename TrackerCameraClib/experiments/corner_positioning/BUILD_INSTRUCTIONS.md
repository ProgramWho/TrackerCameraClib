# 编译配置说明

## 将实验模块添加到Visual Studio项目

### 方法1：手动添加文件到项目

1. 在Visual Studio中打开 `TrackerCameraClib.sln`

2. 在解决方案资源管理器中，右键点击 `TrackerCameraClib` 项目

3. **添加头文件**：
   - 选择 "添加" → "现有项"
   - 导航到 `experiments/corner_positioning/include/`
   - 选择所有 `.h` 文件并添加
   - 在项目中创建筛选器 `experiments\corner_positioning\include`

4. **添加源文件**：
   - 选择 "添加" → "现有项"
   - 导航到 `experiments/corner_positioning/src/`
   - 选择所有 `.cpp` 文件并添加
   - 在项目中创建筛选器 `experiments\corner_positioning\src`

5. **添加UI文件**：
   - 选择 "添加" → "现有项"
   - 导航到 `experiments/corner_positioning/ui/`
   - 选择所有文件（`.ui`, `.h`, `.cpp`）并添加
   - 在项目中创建筛选器 `experiments\corner_positioning\ui`

6. **配置UI文件**：
   - 右键点击 `CornerPositioningWidget.ui`
   - 选择 "属性"
   - 确保 "工具" 设置为 "Qt User Interface Compiler"

### 方法2：使用命令行添加（推荐）

在项目目录下运行PowerShell：

```powershell
# 添加所有实验模块文件到项目
$vcxproj = "TrackerCameraClib\TrackerCameraClib.vcxproj"

# 备份项目文件
Copy-Item $vcxproj "$vcxproj.backup"

Write-Host "请手动编辑 .vcxproj 文件或使用Visual Studio添加文件"
```

### 需要添加的文件列表

**头文件（Header Files）**：
```
experiments/corner_positioning/include/ExperimentDataTypes.h
experiments/corner_positioning/include/LaserSpotDetector.h
experiments/corner_positioning/include/ChessboardDetector.h
experiments/corner_positioning/include/PlaneCalibrator.h
experiments/corner_positioning/include/CornerPositioningExperiment.h
experiments/corner_positioning/ui/CornerPositioningWidget.h
```

**源文件（Source Files）**：
```
experiments/corner_positioning/src/LaserSpotDetector.cpp
experiments/corner_positioning/src/ChessboardDetector.cpp
experiments/corner_positioning/src/PlaneCalibrator.cpp
experiments/corner_positioning/src/CornerPositioningExperiment.cpp
experiments/corner_positioning/ui/CornerPositioningWidget.cpp
```

**UI文件（Form Files）**：
```
experiments/corner_positioning/ui/CornerPositioningWidget.ui
```

---

## 编译步骤

1. **清理项目**：
   ```
   生成 → 清理解决方案
   ```

2. **重新生成**：
   ```
   生成 → 重新生成解决方案
   ```

3. **检查错误**：
   - 如果有编译错误，检查include路径
   - 确保Qt MOC正确处理了UI文件

4. **运行测试**：
   - 启动程序
   - 点击 "🔬 角点定位实验" 按钮
   - 验证实验窗口是否正常打开

---

## 常见问题

### Q1: 找不到头文件

**解决方法**：
- 在项目属性中添加include路径
- 右键项目 → 属性 → C/C++ → 常规 → 附加包含目录
- 添加：`$(ProjectDir)experiments\corner_positioning\include`

### Q2: UI文件未生成头文件

**解决方法**：
- 右键 `CornerPositioningWidget.ui`
- 属性 → 工具 → 选择 "Qt User Interface Compiler"
- 重新生成项目

### Q3: MOC错误

**解决方法**：
- 确保所有包含 `Q_OBJECT` 宏的头文件都被MOC处理
- 右键头文件 → 属性 → 工具 → 选择 "Qt Meta-Object Compiler"

### Q4: 链接错误

**解决方法**：
- 确保所有 `.cpp` 文件都已添加到项目
- 检查是否有重复定义
- 清理并重新生成

---

## 验证安装

编译成功后，运行程序并检查：

1. ✅ 主窗口左侧面板显示 "6. 实验模块" 分组
2. ✅ 点击 "🔬 角点定位实验" 按钮
3. ✅ 实验窗口正常打开
4. ✅ 界面元素显示正常
5. ✅ 日志区域可以显示消息

---

## 快速测试

```cpp
// 在TrackerCameraClib.cpp的构造函数中添加测试代码
qDebug() << "Experiment module available:" 
         << (m_experimentWidget != nullptr ? "Yes" : "No");
```

编译运行，检查调试输出。

---

**如有问题，请参考 `IMPLEMENTATION_COMPLETE.md` 文档。**

