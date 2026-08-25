# RobotPcl

## 定位

点云与深度视觉领域后端库。

## 类型

- **DynamicLibrary (DLL)**
- 输出：`E:\Robot\bin\x64(d)\RobotPcl.dll`

## 职责

- 点云模型、特征块数据结构
- 深度图反投影、法向估计
- 特征相对高度等规划辅助算法
- 供 YOLO 分割、手眼标定、点云处理模块使用

## 依赖

- `RobotBackend`
- PCL SDK（头文件 `SDK/pcl/`，链接库统一在 `bin/x64(d)/`）

## 目录结构

```
inc/model/     点云模型
inc/planning/  规划相关算法
inc/vision/    深度与反投影
src/
```

## 依赖关系

```
RobotModelViewer / RobotHandEyeCalibration / RobotPointCloudProcessing
    → RobotPcl → RobotBackend
```

## 相关文档

- [解决方案索引](../README.md)
- [深度点云推导](../../bin/resource/docs/depth_to_pointcloud_derivation.md)
