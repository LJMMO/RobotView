# RobotBackend

## 定位

后端基础动态库，全解决方案的公用中立服务层。

## 类型

- **DynamicLibrary (DLL)**
- 输出：`E:\Robot\bin\x64(d)\RobotBackend.dll`

## 职责

- 核心类型与数学（`Pose6d`、`RobotTransform3d` 等）
- 全局数据管理器 `RobotDataManager` 与 `RobotDataObject`
- 对象展示辅助：`robotDataKindLabel`、`robotDataObjectDisplaySummary`
- 工程包读写（`.jun` / `RobotJunProject`）
- 应用设置、路径、日志、设备抽象
- 场景模型后端数据结构

## 依赖

- Qt Core / Gui（无 Qt Widgets、无 OSG）

## 目录结构

```
inc/
  core/      基础类型与数学
  data/      数据管理器、RobotDataObject
  io/        工程包、压缩、日志
  app/       设置与路径
  model/     场景模型后端
  device/    设备抽象
src/         与 inc 对应
```

## 依赖关系

```
RobotBackend  ← 所有后端库、RobotFrontendBase
```

## 构建

- 配置：`Debug|x64` / `Release|x64`
- 工具集：v142，C++17

## 相关文档

- [解决方案索引](../README.md)
- [产品介绍](../../README.md)
