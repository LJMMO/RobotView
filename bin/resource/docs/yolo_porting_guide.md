# YOLO 分割功能移植清单

本文说明：若要把本仓库中的 **YOLOv8-Seg 分割推理 +（可选）深度反投影点云** 移植到其它软件，需要带走哪些代码、依赖与资源。

---

## 1. 功能分层（建议按层移植）

```
┌─────────────────────────────────────────────────────────┐
│  UI 壳（可重写）                                          │
│  RobotYoloSegPanelWidget / LoadModelDialog / ResultDialog │
│  RobotHandEyeModule 中的 YOLO 编排逻辑                     │
└──────────────────────────┬──────────────────────────────┘
                           │
┌──────────────────────────▼──────────────────────────────┐
│  核心推理（必移植）                                        │
│  RobotYoloSegEngine + Types + ColorImageLoader            │
│  + ONNX Runtime + OpenCV                                  │
└──────────────────────────┬──────────────────────────────┘
                           │ 可选
┌──────────────────────────▼──────────────────────────────┐
│  深度 → 点云桥（需要 3D 时再移植）                          │
│  RobotYoloDepthOverlay + RobotDepthPointCloudBuilder      │
│  + RobotPointCloudModel / FeatureBlock                    │
└─────────────────────────────────────────────────────────┘
```

| 层级 | 是否必须 | 说明 |
|------|----------|------|
| A. 核心推理 | **必须** | ONNX 加载、letterbox、推理、实例 mask 解码 |
| B. 设置存储 | 建议 | 相机内参 / depthScale 的 JSON 读写 |
| C. Qt UI | 可替换 | 本仓库 UI 可整段重写，只保留调用引擎的 API |
| D. 深度点云 | 可选 | 有 RGB+深度+内参时才需要 |
| E. 三维显示 / 工程持久化 | 目标软件自定 | 本仓库通过信号接到 ModelViewer / `.jun` |

---

## 2. 必移植：核心推理文件

### 2.1 源码（`RobotCameraCalibration`）

| 文件 | 作用 |
|------|------|
| `Robot/RobotCameraCalibration/inc/vision/RobotYoloSegTypes.h` | 参数、检测框、分割结果结构体 |
| `Robot/RobotCameraCalibration/inc/vision/RobotYoloSegEngine.h` | 引擎 API（加载 / 准备分辨率 / 推理） |
| `Robot/RobotCameraCalibration/src/vision/RobotYoloSegEngine.cpp` | ONNX Runtime 会话、预处理、NMS、mask 解码 |
| `Robot/RobotCameraCalibration/inc/vision/RobotColorImageLoader.h` | 读彩色图（BGR `cv::Mat`） |
| `Robot/RobotCameraCalibration/src/vision/RobotColorImageLoader.cpp` | OpenCV 读图实现 |

### 2.2 间接依赖（路径 / 类名 YAML）

引擎通过 `RobotAppPaths` 找默认模型与类别名，需一并移植或改成你方路径接口：

| 文件 | 作用 |
|------|------|
| `Robot/RobotBackend/inc/app/RobotAppPaths.h` | `yoloResourceDir` / `yoloSegModelPath` / `yoloDatasetYamlPath` 等声明 |
| `Robot/RobotBackend/src/app/RobotAppPaths.cpp` | 默认解析为 exe 旁 `../resource/yolov8` |

移植时可删掉对 `RobotAppPaths` 的依赖，改为构造函数 / 配置项传入 ONNX 路径与 `dataset.yaml`。

### 2.3 对外最小 API（对接目标软件）

```text
RobotYoloSegEngine engine;
engine.loadModelAndPrepare(onnxPath, inputW, inputH, err);
engine.inferFromFile(imagePath, params, result, err);
// result.detections[] → box / score / classId / mask
RobotYoloSegEngine::renderAnnotatedImage(bgr, detections, annotated);
```

---

## 3. 建议移植：设置与深度叠加

| 文件 | 作用 |
|------|------|
| `Robot/RobotCameraCalibration/inc/io/RobotYoloSettingsStore.h` | 内参 + depthScale 结构 |
| `Robot/RobotCameraCalibration/src/io/RobotYoloSettingsStore.cpp` | 读写 `yolo_settings.json` |
| `Robot/RobotCameraCalibration/inc/vision/RobotCameraModel.h` | `RobotCameraIntrinsics`（fx/fy/cx/cy） |
| `Robot/RobotCameraCalibration/inc/vision/RobotYoloDepthOverlay.h` | 检测 mask 合并 / 深度图叠加 |
| `Robot/RobotCameraCalibration/src/vision/RobotYoloDepthOverlay.cpp` | OpenCV mask 运算与着色 |

运行时设置文件位置（本仓库约定）：

- `bin/resource/calibration/yolo_settings.json`

---

## 4. 可选移植：深度 → 彩色点云（`RobotPcl`）

仅当你需要「分割 mask + 深度图 → 三维点云 / 特征块」时带走：

| 文件 | 作用 |
|------|------|
| `Robot/RobotPcl/inc/vision/RobotDepthPointCloudBuilder.h` | 深度加载、按 mask 反投影 |
| `Robot/RobotPcl/src/vision/RobotDepthPointCloudBuilder.cpp` | 针孔模型，单位米 |
| `Robot/RobotPcl/inc/vision/RobotDepthImageInfo.h` | 深度图格式信息 |
| `Robot/RobotPcl/inc/vision/RobotPclIntrinsics.h` | 内参给 builder |
| `Robot/RobotPcl/inc/core/RobotColoredPointCloud.h` | 彩色点云容器 |
| `Robot/RobotPcl/inc/model/RobotPointCloudModel.h` | 场景点云对象 |
| `Robot/RobotPcl/src/model/RobotPointCloudModel.cpp` | 实现 |
| `Robot/RobotPcl/inc/model/RobotPointCloudFeatureBlock.h` | 每个检测实例的特征块 |

数学说明可参考：`bin/resource/docs/depth_to_pointcloud_derivation.md`。

---

## 5. UI 层（本仓库实现，目标软件可重写）

这些文件**不是算法核心**，但若要复用现有交互可直接拷贝：

| 文件 | 作用 |
|------|------|
| `Robot/RobotHandEyeCalibration/inc/ui/RobotYoloSegPanelWidget.h/.cpp` | 「YOLO 分割」停靠面板 |
| `Robot/RobotHandEyeCalibration/inc/ui/RobotYoloLoadModelDialog.h/.cpp` | 选择 ONNX + 输入宽高 |
| `Robot/RobotHandEyeCalibration/inc/ui/RobotYoloDetectionResultDialog.h/.cpp` | 检测列表、删除/恢复实例 |
| `Robot/RobotHandEyeCalibration/src/ui/RobotHandEyeModule.cpp`（及 `.h` 中 YOLO 相关成员） | 加载模型、异步推理、发点云信号、预览切换 |

编排流程（移植时按此重接即可）：

1. 选图 → 加载 BGR  
2. 选 ONNX → `loadModelAndPrepare`  
3. 推理 → `QtConcurrent` / 后台线程调 `inferFromFile`  
4. 画标注图；若有深度 → overlay + `RobotDepthPointCloudBuilder`  
5. 发出点云给三维宿主（本仓库信号：`yoloPointCloudModelReady` / `yoloPointCloudClearRequested`）

与三维预览的接线（仅本仓库，一般**不移植**）：

- `Robot/RobotView/src/app/RobotDocument.cpp`：HandEye → ModelViewer 信号连接  
- `Robot/RobotModelViewer/...`：`displayPointCloudModel` / `clearPointCloudModels`

---

## 6. 第三方运行时依赖

### 6.1 编译头文件（SDK）

| 库 | 路径 |
|----|------|
| ONNX Runtime | `SDK/onnxruntime/include/` |
| OpenCV 4.5.5 | `SDK/opencv/include/` |

### 6.2 链接库

| 配置 | 库 |
|------|-----|
| Debug | `onnxruntime.lib` + `opencv_world455d.lib` |
| Release | `onnxruntime.lib` + `opencv_world455.lib` |

当前工程链接目录仍指向 `SDK/onnxruntime/lib`、`SDK/opencv/lib/lib(d)`。

### 6.3 运行时 DLL（需与 exe 同目录或 PATH）

本仓库统一放在：

- Debug → `bin/x64d/`
- Release → `bin/x64/`

至少需要：

| DLL | 说明 |
|-----|------|
| `onnxruntime.dll` | 推理 |
| `onnxruntime_providers_shared.dll` | ORT 提供者 |
| `opencv_world455(d).dll` | 图像处理 |
| `opencv_videoio_ffmpeg455_64.dll` 等 | OpenCV 视频后端（读图通常也带上） |

若整库链接本仓库 DLL，还要带上：`RobotCameraCalibration.dll`、（点云时）`RobotPcl.dll`、`RobotBackend.dll`。

---

## 7. 模型与资源文件

默认资源根：`bin/resource/yolov8/`（相对 exe 为 `../resource/yolov8`）

| 资源 | 路径 | 说明 |
|------|------|------|
| 默认 ONNX | `bin/resource/yolov8/best.onnx` | YOLOv8-Seg |
| 类别名 | `bin/resource/yolov8/dataset.yaml` | `nc` / names |
| 设置 | `bin/resource/calibration/yolo_settings.json` | 内参、depthScale |

模型约定：YOLOv8 **分割** ONNX，双输出（检测 + mask proto）；输入尺寸需与训练一致（引擎可 `queryModelInputSize`）。

---

## 8. 最小移植包 vs 完整移植包

### 方案 A：只要「图片 → 分割结果」（最小）

带走：

1. §2 核心推理 5 个文件（+ 自研路径配置，可去掉 `RobotAppPaths`）  
2. ONNX Runtime + OpenCV  
3. `best.onnx` + `dataset.yaml`  

目标软件自己写 UI，调用 `RobotYoloSegEngine` 即可。

### 方案 B：分割 + 深度点云

在方案 A 基础上再加：

1. §3 DepthOverlay + SettingsStore + CameraIntrinsics  
2. §4 `RobotPcl` 反投影与点云模型  
3. 目标软件的三维显示层（不必带 OSG / ModelViewer）

### 方案 C：复用本仓库整套 UI

在方案 B 基础上再加 §5 全部 HandEye YOLO 控件，并依赖 Qt Widgets；三维仍建议在目标软件重接信号。

---

## 9. 本仓库不建议直接整包拷贝的部分

| 内容 | 原因 |
|------|------|
| `RobotView` / `RobotDocument` | 应用外壳接线，与目标软件架构无关 |
| `RobotModelViewer` OSG 显示 | 三维宿主应换目标软件自己的 |
| 手眼标定会话 / 棋盘格逻辑 | 与 YOLO 算法无关，仅同模块共存 |
| `.jun` 工程格式 | YOLO 会话状态当前未完整序列化；点云若已进场景才随几何保存 |

---

## 10. 移植检查清单

- [ ] 编译通过：`RobotYoloSegEngine` + Ort + OpenCV  
- [ ] 运行目录有 `onnxruntime*.dll`、`opencv_world*.dll`  
- [ ] 能 `loadModelAndPrepare` 打开自有 / `best.onnx`  
- [ ] `inferFromFile` 返回 detections + mask  
- [ ] （可选）内参 + depthScale + 深度图 → 点云  
- [ ] （可选）类别名与 `dataset.yaml` 一致  
- [ ] 输入宽高与 ONNX 静态尺寸一致（或走引擎查询）

---

## 11. 相关源码快速索引

```
核心：
  RobotCameraCalibration/inc|src/vision/RobotYoloSeg*
  RobotCameraCalibration/inc|src/vision/RobotColorImageLoader.*
  RobotCameraCalibration/inc|src/io/RobotYoloSettingsStore.*
  RobotCameraCalibration/inc|src/vision/RobotYoloDepthOverlay.*

UI：
  RobotHandEyeCalibration/inc|src/ui/RobotYolo*
  RobotHandEyeCalibration/.../RobotHandEyeModule.*（YOLO 相关）

点云：
  RobotPcl/inc|src/vision/RobotDepthPointCloudBuilder.*
  RobotPcl/inc|src/model/RobotPointCloud*

路径：
  RobotBackend/inc|src/app/RobotAppPaths.*
```
