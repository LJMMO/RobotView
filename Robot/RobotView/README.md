# RobotView

## 定位

应用外壳，解决方案中**唯一可执行程序**。

## 类型

- **Application (EXE)**
- 输出：`E:\Robot\bin\x64(d)\RobotView.exe`
- 启动时默认 **最大化** 窗口

## 职责

- 主窗口、菜单、多文档工作区（`.jun` 标签页）
- 创建并编排各 `RobotWorkspaceModule` 功能模块
- 注入全局 `RobotDataManager`（每文档独立实例）
- 模块间信号连接（`RobotDocument`）
- 左侧停靠可见性：默认 **属性 / 设备库 / 数据管理器**；其余面板通过底部标签右键菜单切换
- 程序导出入口：机械臂属性「导出程序…」→ `RobotProgramExportModule::showExportDialog`

## 依赖

- 全部功能库与后端库（通过项目引用链）

## 目录结构

```
inc/app/     RobotDocument、工程文档
src/app/     RobotView 主程序与外壳逻辑
resources/   图标与静态资源
```

## 工作区模块

| 模块 | 说明 |
|------|------|
| RobotModelViewer | 三维预览（默认中心页） |
| RobotDeviceLibrary | 设备与程序 |
| RobotHandEyeCalibration | 手眼标定、YOLO 分割 |
| RobotPointCloudProcessing | 点云处理 |
| RobotTpStrategyModule | 轨迹规划策略 |
| RobotProgramExportModule | 程序导出（无停靠，对话框触发） |

## 构建

```powershell
msbuild RobotView.vcxproj /p:Configuration=Debug /p:Platform=x64
```

Agent 构建日志输出到 `E:\Robot\bin\resource\cursorlog\`。

## 相关文档

- [产品介绍](../../README.md)
- [解决方案索引](../README.md)
