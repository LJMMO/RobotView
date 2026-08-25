# RobotTpStrategy

## 定位

轨迹规划策略**后端**库（无界面）。

## 类型

- **DynamicLibrary (DLL)**
- 输出：`E:\Robot\bin\x64(d)\RobotTpStrategy.dll`

## 职责

- 策略注册表、工厂与运行时 `RobotTpStrategyManager`
- 策略管线 `RobotTpStrategyPipeline`、参数模式
- 工艺过程目录与坐标变换辅助

## 依赖

- `RobotBackend`
- `RobotKinematics`、`RobotOCC`、`RobotPcl`（策略实现所需）

## 目录结构

```
inc/planning/
src/planning/
```

## 依赖关系

```
RobotTpStrategyModule → RobotTpStrategy → RobotBackend / 领域库
```

## 相关文档

- [解决方案索引](../README.md)
- [RobotTpStrategyModule](../RobotTpStrategyModule/README.md)
