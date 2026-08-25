# RobotProgramExportModule

## 定位

程序导出功能界面模块（**对话框**模式，无停靠面板）。

## 类型

- **DynamicLibrary (DLL)**，实现 `RobotWorkspaceModule`
- 输出：`E:\Robot\bin\x64(d)\RobotProgramExportModule.dll`

## 职责

- `RobotProgramExportDialog`：非模态导出对话框，内嵌 `RobotProgramExportPanel`
- 后处理器选择、输出目录、导出选项
- `setExportContext()`：注入当前机械臂、程序集、坐标系
- 调用 `RobotProgramExportService` 执行导出
- `docks()` 返回空列表（不再使用右侧停靠）

## 依赖

- `RobotFrontendBase`
- `RobotBackend`
- `RobotProgramExport`
- `RobotKinematics`

## 目录结构

```
inc/ui/      RobotProgramExportModule、RobotProgramExportDialog、导出面板
src/ui/
```

## 模块接口

- 类：`RobotProgramExportModule`
- 中心页：占位提示（实际从属性页打开对话框）
- `showExportDialog(QWidget* parent)`：由 `RobotDocument` 调用

## 入口

1. 选中机械臂 → 左侧「属性」→ **导出程序…**
2. `exportProgramRequested` → `RobotDocument` 填充上下文并 `showExportDialog`

## 相关文档

- [解决方案索引](../README.md)
- [RobotProgramExport](../RobotProgramExport/README.md)
- [RobotDeviceLibrary](../RobotDeviceLibrary/README.md)
