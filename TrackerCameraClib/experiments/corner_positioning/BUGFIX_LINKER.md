# 链接错误修复

## 问题

链接错误：
```
LNK2019 无法解析的外部符号 "public: __cdecl Experiment::CornerPositioningWidget::CornerPositioningWidget(...)"
LNK2019 无法解析的外部符号 "public: void __cdecl Experiment::CornerPositioningWidget::SetHandEyeResult(...)"
```

## 原因

实验模块的源文件（`.cpp`）和头文件（`.h`）没有被添加到 Visual Studio 项目中，导致这些文件没有被编译和链接。

## 修复内容

### 1. 修改 `TrackerCameraClib.vcxproj`

#### 添加源文件和头文件到编译列表

在 `<ItemGroup>` 中添加：

**源文件（ClCompile）：**
```xml
<ClCompile Include="experiments\corner_positioning\src\LaserSpotDetector.cpp" />
<ClCompile Include="experiments\corner_positioning\src\ChessboardDetector.cpp" />
<ClCompile Include="experiments\corner_positioning\src\PlaneCalibrator.cpp" />
<ClCompile Include="experiments\corner_positioning\src\CornerPositioningExperiment.cpp" />
<ClCompile Include="experiments\corner_positioning\ui\CornerPositioningWidget.cpp" />
```

**头文件（ClInclude）：**
```xml
<ClInclude Include="experiments\corner_positioning\include\ExperimentDataTypes.h" />
<ClInclude Include="experiments\corner_positioning\include\LaserSpotDetector.h" />
<ClInclude Include="experiments\corner_positioning\include\ChessboardDetector.h" />
<ClInclude Include="experiments\corner_positioning\include\PlaneCalibrator.h" />
```

**Qt MOC 头文件（QtMoc）：**
```xml
<QtMoc Include="experiments\corner_positioning\ui\CornerPositioningWidget.h" />
<QtMoc Include="experiments\corner_positioning\include\CornerPositioningExperiment.h" />
```

**Qt UI 文件（QtUic）：**
```xml
<QtUic Include="experiments\corner_positioning\ui\CornerPositioningWidget.ui" />
```

#### 添加包含目录

在 Debug 和 Release 配置的 `<AdditionalIncludeDirectories>` 中添加：
```xml
$(ProjectDir)experiments\corner_positioning\include
```

完整路径示例（Debug）：
```xml
<AdditionalIncludeDirectories>D:\02_Professional\03_Library\opencv\build\include;$(ProjectDir)include;$(ProjectDir)experiments\corner_positioning\include;D:\02_Professional\01_Program\05_Vision\MVS\Development\Includes;%(AdditionalIncludeDirectories)</AdditionalIncludeDirectories>
```

### 2. 修改 `TrackerCameraClib.vcxproj.filters`

#### 添加文件夹过滤器

```xml
<Filter Include="Experiments">
  <UniqueIdentifier>{E1234567-89AB-CDEF-0123-456789ABCDEF}</UniqueIdentifier>
</Filter>
<Filter Include="Experiments\CornerPositioning">
  <UniqueIdentifier>{E2345678-9ABC-DEF0-1234-56789ABCDEF0}</UniqueIdentifier>
</Filter>
<Filter Include="Experiments\CornerPositioning\Source">
  <UniqueIdentifier>{E3456789-ABCD-EF01-2345-6789ABCDEF01}</UniqueIdentifier>
</Filter>
<Filter Include="Experiments\CornerPositioning\Header">
  <UniqueIdentifier>{E4567890-BCDE-F012-3456-789ABCDEF012}</UniqueIdentifier>
</Filter>
<Filter Include="Experiments\CornerPositioning\UI">
  <UniqueIdentifier>{E5678901-CDEF-0123-4567-89ABCDEF0123}</UniqueIdentifier>
</Filter>
```

#### 分配文件到过滤器

**源文件：**
```xml
<ClCompile Include="experiments\corner_positioning\src\LaserSpotDetector.cpp">
  <Filter>Experiments\CornerPositioning\Source</Filter>
</ClCompile>
<!-- 其他源文件类似 -->
```

**头文件：**
```xml
<ClInclude Include="experiments\corner_positioning\include\ExperimentDataTypes.h">
  <Filter>Experiments\CornerPositioning\Header</Filter>
</ClInclude>
<!-- 其他头文件类似 -->
```

**UI 文件：**
```xml
<QtUic Include="experiments\corner_positioning\ui\CornerPositioningWidget.ui">
  <Filter>Experiments\CornerPositioning\UI</Filter>
</QtUic>
```

## 验证

### 方法1：在 Visual Studio 中检查

1. 打开 Visual Studio
2. 在"解决方案资源管理器"中，应该能看到新的文件夹结构：
   ```
   TrackerCameraClib
   ├── Experiments
   │   └── CornerPositioning
   │       ├── Source
   │       │   ├── LaserSpotDetector.cpp
   │       │   ├── ChessboardDetector.cpp
   │       │   ├── PlaneCalibrator.cpp
   │       │   └── CornerPositioningExperiment.cpp
   │       ├── Header
   │       │   ├── ExperimentDataTypes.h
   │       │   ├── LaserSpotDetector.h
   │       │   ├── ChessboardDetector.h
   │       │   ├── PlaneCalibrator.h
   │       │   └── CornerPositioningExperiment.h
   │       └── UI
   │           ├── CornerPositioningWidget.h
   │           └── CornerPositioningWidget.ui
   ```

### 方法2：重新编译

```
生成 → 清理解决方案
生成 → 重新生成解决方案
```

应该不再有 LNK2019 链接错误。

## 文件清单

### 已添加到项目的文件（共12个）

**源文件（5个）：**
1. `experiments\corner_positioning\src\LaserSpotDetector.cpp`
2. `experiments\corner_positioning\src\ChessboardDetector.cpp`
3. `experiments\corner_positioning\src\PlaneCalibrator.cpp`
4. `experiments\corner_positioning\src\CornerPositioningExperiment.cpp`
5. `experiments\corner_positioning\ui\CornerPositioningWidget.cpp`

**头文件（4个）：**
1. `experiments\corner_positioning\include\ExperimentDataTypes.h`
2. `experiments\corner_positioning\include\LaserSpotDetector.h`
3. `experiments\corner_positioning\include\ChessboardDetector.h`
4. `experiments\corner_positioning\include\PlaneCalibrator.h`

**Qt MOC 头文件（2个）：**
1. `experiments\corner_positioning\include\CornerPositioningExperiment.h`
2. `experiments\corner_positioning\ui\CornerPositioningWidget.h`

**Qt UI 文件（1个）：**
1. `experiments\corner_positioning\ui\CornerPositioningWidget.ui`

## 状态

✅ 已添加所有12个文件到 Visual Studio 项目
✅ 已配置包含目录（Debug 和 Release）
✅ 已配置文件过滤器（在解决方案资源管理器中正确显示）

## 下一步

重新编译项目，应该能够成功链接所有实验模块的代码。

