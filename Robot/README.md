# Robot 解决方案

Visual Studio 解决方案入口：`Robot.sln`  
产品介绍与用户指南见仓库根目录 [`../README.md`](../README.md)。

## 工程一览

| 工程 | 类型 | 说明 |
|------|------|------|
| [RobotView](RobotView/README.md) | EXE | 应用外壳，多文档工作区 |
| [RobotFrontendBase](RobotFrontendBase/README.md) | DLL | 前端基础：模块接口、主题、数据管理器 UI |
| [RobotBackend](RobotBackend/README.md) | DLL | 后端基础：数据管理器、.jun I/O、核心类型 |
| [RobotModelViewer](RobotModelViewer/README.md) | DLL | 三维预览与场景编辑 |
| [RobotDeviceLibrary](RobotDeviceLibrary/README.md) | DLL | 设备库与运动程序编辑、信号 Dock |
| [RobotDeviceComm](RobotDeviceComm/README.md) | DLL | 虚实通信：信号图、网关客户端、绑定引擎 |
| [RobotHandEyeCalibration](RobotHandEyeCalibration/README.md) | DLL | 手眼标定与 YOLO 分割 |
| [RobotPointCloudProcessing](RobotPointCloudProcessing/README.md) | DLL | 点云处理 |
| [RobotTpStrategyModule](RobotTpStrategyModule/README.md) | DLL | 轨迹规划策略 UI |
| [RobotProgramExportModule](RobotProgramExportModule/README.md) | DLL | 程序导出（对话框） |
| [RobotKinematics](RobotKinematics/README.md) | DLL | 运动学、程序仿真、坐标系 |
| [RobotRobWork](RobotRobWork/README.md) | DLL | RobWork 适配 |
| [RobotOCC](RobotOCC/README.md) | DLL | OCCT CAD 后端 |
| [RobotPcl](RobotPcl/README.md) | DLL | 点云与深度视觉后端 |
| [RobotCameraCalibration](RobotCameraCalibration/README.md) | DLL | 手眼标定算法 |
| [RobotTpStrategy](RobotTpStrategy/README.md) | DLL | 轨迹规划策略后端 |
| [RobotProgramExport](RobotProgramExport/README.md) | DLL | 程序导出后端 |

## 分层与依赖

```
RobotView
  └─ 功能库（ModelViewer / DeviceLibrary / HandEye / …）
       └─ RobotFrontendBase
            └─ RobotBackend
  功能库 ──► 领域后端（Kinematics / OCC / Pcl / …）──► RobotBackend
```

依赖只能自上而下，禁止反向引用。详见 [`.cursor/rules/project-structure.mdc`](.cursor/rules/project-structure.mdc)。

## 构建

- 配置：`Debug|x64` / `Release|x64`
- 工具集：v142，C++17
- 主验证目标：`RobotView.vcxproj`
- 输出目录：`E:\Robot\bin\x64d\`（Debug）、`E:\Robot\bin\x64\`（Release）
- Sidecar 网关：`E:\Robot\Tools\RobotCommGateway\` → 部署至 `E:\Robot\bin\resource\comm_gateway\`
- HSL SDK：`E:\Robot\SDK\HslCommunication\`（见 `README-Robot.md`，`build.ps1` 重建 DLL）

## 开发约定（摘要）

| 约定 | 路径 |
|------|------|
| 动态库统一目录 | [`.cursor/rules/unified-bin-libs.mdc`](.cursor/rules/unified-bin-libs.mdc) |
| 属性统一左侧停靠 | [`.cursor/rules/properties-dock.mdc`](.cursor/rules/properties-dock.mdc) |
| Agent 构建日志 | `E:\Robot\bin\resource\cursorlog\` |
