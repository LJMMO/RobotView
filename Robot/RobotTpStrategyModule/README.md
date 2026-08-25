# RobotTpStrategyModule

## 定位

轨迹规划策略功能界面模块。

## 类型

- **DynamicLibrary (DLL)**，实现 `RobotWorkspaceModule`
- 输出：`E:\Robot\bin\x64(d)\RobotTpStrategyModule.dll`

## 职责

- 策略选择与参数配置 UI
- 调用 `RobotTpStrategy` 执行规划
- 将规划结果写回程序或场景

## 依赖

- `RobotFrontendBase`
- `RobotBackend`
- `RobotTpStrategy`

## 目录结构

```
inc/ui/
src/ui/
```

## 模块接口

- 类：`RobotTpStrategyModule`
- 停靠：轨迹规划面板（默认隐藏）

## 相关文档

- [解决方案索引](../README.md)
- [RobotTpStrategy](../RobotTpStrategy/README.md)
