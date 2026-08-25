# RobotCameraCalibration

## 定位

相机标定与手眼标定**算法**后端库（无界面）。

## 类型

- **DynamicLibrary (DLL)**
- 输出：`E:\Robot\bin\x64(d)\RobotCameraCalibration.dll`

## 职责

- 棋盘格角点检测、PnP、Tsai 等手眼标定算法
- 标定样本与结果数据结构
- 供 `RobotHandEyeCalibration` 功能库调用

## 依赖

- `RobotBackend`

## 目录结构

```
inc/calibration/   标定器与数据结构
inc/handeye/       位姿与数学
src/
```

## 依赖关系

```
RobotHandEyeCalibration → RobotCameraCalibration → RobotBackend
```

## 相关文档

- [解决方案索引](../README.md)
- [RobotHandEyeCalibration](../RobotHandEyeCalibration/README.md)
