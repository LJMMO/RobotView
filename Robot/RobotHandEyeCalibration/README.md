# RobotHandEyeCalibration

## 定位

手眼标定与 YOLO 分割功能界面模块。

## 类型

- **DynamicLibrary (DLL)**，实现 `RobotWorkspaceModule`
- 输出：`E:\Robot\bin\x64(d)\RobotHandEyeCalibration.dll`

## 职责

- 眼在手上 / 眼在手外标定向导 UI
- 图像加载、角点检测、样本管理
- 调用 `RobotCameraCalibration` 执行标定
- **YOLO 分割**：ONNX 推理、深度叠加、特征点云写入场景
- 标定结果写入工程或全局 Store

## 依赖

- `RobotFrontendBase`
- `RobotBackend`
- `RobotCameraCalibration`
- `RobotPcl`（深度/点云相关流程）

## 目录结构

```
inc/ui/      模块、标定向导、YOLO 面板
src/ui/
```

## 模块接口

- 类：`RobotHandEyeModule`（`RobotHandEyeCalibrationModule`）
- 停靠：标定参数、YOLO 分割等（默认隐藏，可通过左侧标签菜单打开）

## 相关文档

- [解决方案索引](../README.md)
- [RobotCameraCalibration](../RobotCameraCalibration/README.md)
- [YOLO 移植指南](../../bin/resource/docs/yolo_porting_guide.md)
