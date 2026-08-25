# RobotKinematics

## 定位

运动学与机器人程序仿真后端库。

## 类型

- **DynamicLibrary (DLL)**
- 输出：`E:\Robot\bin\x64(d)\RobotKinematics.dll`

## 职责

- 机械臂设备 `RobotArmDevice`、设备注册表
- URDF 导入、DH/URDF 运动学、解析/数值 IK
- **坐标系**：`RobotArmFrameSet`、`RobotArmFrameKinematics`、`RobotProgramFrameContext`
  - UF 下 TCP 目标 ↔ 基座法兰位姿转换
  - SetUserFrame / SetToolFrame 运行时上下文
- 机器人程序树 `RobotRobotProgram`、`RobotArmProgramSet`、`RobotProgramNode`
- 程序仿真 `RobotProgramSimulator`（LIN/CIRC 在 UF 下按 TCP 过点验证）
- 笛卡尔路径采样 `RobotCartesianPathSampler`

## 依赖

- `RobotBackend`
- `RobotRobWork`（FK/IK 适配）

## 目录结构

```
inc/
  device/       机械臂设备
  kinematics/   运动学求解
  simulation/   程序、仿真、坐标系
  io/           URDF 导入、机型目录
  model/        连杆可视化数据
src/
```

## 依赖关系

```
RobotDeviceLibrary / RobotModelViewer / RobotProgramExport / RobotTpStrategy
    → RobotKinematics → RobotRobWork → RobotBackend
```

## 相关文档

- [解决方案索引](../README.md)
- [RobotRobWork](../RobotRobWork/README.md)
- [RobotDeviceLibrary](../RobotDeviceLibrary/README.md)
