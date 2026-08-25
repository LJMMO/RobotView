# RobotPointCloudProcessing

## 定位

点云处理功能模块。

## 类型

- **DynamicLibrary (DLL)**，实现 `RobotWorkspaceModule`
- 输出：`E:\Robot\bin\x64(d)\RobotPointCloudProcessing.dll`

## 职责

- 点云加载、滤波、分割与可视化
- 特征块编辑与规划数据准备
- 与三维预览、轨迹策略模块协作

## 依赖

- `RobotFrontendBase`
- `RobotBackend`
- `RobotPcl`

## 目录结构

```
inc/ui/
src/ui/
```

## 模块接口

- 类：`RobotPointCloudProcessingModule`
- 停靠：点云处理面板（默认隐藏）

## 相关文档

- [解决方案索引](../README.md)
- [RobotPcl](../RobotPcl/README.md)
