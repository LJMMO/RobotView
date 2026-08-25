# Robot 工业软件平台 — 项目介绍

> 面向机器人仿真、三维场景编辑、设备编程与手眼标定的桌面应用。  
> 技术栈：C++17 · Qt 5.14 · OpenSceneGraph · Open CASCADE · PCL · RobWork

---

## 1. 一句话说明

**RobotView** 是唯一可执行程序：以多文档工作区管理若干独立 `.jun` 工程，每个工程拥有独立的三维场景、设备与程序、标定数据；左侧停靠「属性」统一编辑对象，底部「运行信息」显示在中间视口下方。

---

## 2. 主界面概览

<!-- 📷 插图：主窗口全貌（多标签 + 左右停靠 + 中间三维视口 + 视口下方运行信息） -->
![主界面全貌](bin/resource/docs/images/01-main-workspace.png)

> **插图占位说明**  
> 请将截图保存为：`E:\Robot\bin\resource\docs\images\01-main-workspace.png`  
> 建议内容：新建工程后的主窗口，标出文档标签、左侧功能页、三维视口、属性停靠框、运行信息。

| 区域 | 说明 |
|------|------|
| 顶部菜单 | 文件（新建/打开/保存/关闭工程）、功能（导入点云/CAD）、主题与设置 |
| 文档标签 | 每个标签 = 一个独立 `.jun` 工作区 |
| 左侧停靠 | 默认显示 **属性**、**设备库**、**数据管理器**；其余面板可通过底部标签右键菜单显示/隐藏 |
| 中央视口 | OSG 三维场景（单位：**mm**） |
| 右侧停靠 | 设备参数、程序树、轨迹规划等（按需显示） |
| 视口下方 | 运行信息（日志），仅位于中间主界面下方 |

---

## 3. 多文档工作区

<!-- 📷 插图：两个工程标签并排/切换，场景内容互不干扰 -->
![多文档切换](bin/resource/docs/images/02-multi-document.png)

> **插图占位**：`bin/resource/docs/images/02-multi-document.png`  
> 建议：两个标签分别导入不同 STEP/点云后切换，体现隔离。

- **新建** `Ctrl+N`：新标签 + 空工作区  
- **打开** `Ctrl+O`：在新标签加载 `.jun`（同一文件已打开则切到已有标签）  
- **保存 / 另存为** `Ctrl+S` / `Ctrl+Shift+S`  
- **关闭** `Ctrl+W`：脏工程提示保存  
- 未保存修改在标签标题与窗口标题显示 `*`

工程文件 `.jun` 为 ZIP 容器，内嵌场景几何（B-Rep / 点云）、设备 URDF、运动程序与标定 JSON。

---

## 4. 三维预览与场景编辑

<!-- 📷 插图：CAD 模型 + 移动罗盘 -->
![三维场景与罗盘](bin/resource/docs/images/03-scene-compass.png)

> **插图占位**：`bin/resource/docs/images/03-scene-compass.png`  
> 建议：选中 CAD 或点云后显示本体坐标罗盘，可拖动平移/旋转。

主要能力：

- 导入 CAD（STEP/IGES/STL/OBJ 等，OCCT）
- 导入 PLY 点云（自动识别 mm/米并归一到场景 mm）
- 选中模型后显示移动罗盘；属性面板编辑位姿
- Solid 建模、模型布尔/挖洞等（视口工具条）
- 地板网格、场景光照等可配置项

场景坐标系约定：**1 单位 = 1 mm**（见 `RobotModelViewer/inc/ui/osg/RobotOsgSceneUnits.h`）。  
点云算法与运动学后端使用 SI 米，进入 OSG 前经 `metersToScene()` 转换。

---

## 5. 设备库与运动程序

<!-- 📷 插图：导入 URDF 机械臂 + 程序树 / LIN 指令 -->
![设备库与程序](bin/resource/docs/images/04-device-program.png)

> **插图占位**：`bin/resource/docs/images/04-device-program.png`  
> 建议：设备树中的机械臂 + 右侧设备参数/指令列表 + 视口中的臂与轨迹点。

- 导入 URDF / 设备目录
- 用户坐标系（UF）/ 工具坐标系（UT）与 SetUserFrame / SetToolFrame 指令
- 关节角、基座位姿、IK；运动程序（P2P / LIN / CIRC 等）与场景轨迹点联动
- 程序播放 / 暂停 / 停止（UF 下 TCP 目标仿真）
- **导出程序…**：机械臂属性 → 非模态导出对话框（见 [RobotProgramExportModule](Robot/RobotProgramExportModule/README.md)）

---

## 5.1 数据管理器

左侧「数据管理器」以树形展示当前工程在 `RobotDataManager` 中注册的全部对象，与设备库、场景选中联动：

- **场景对象**：点云、CAD、轨迹点等；选中后视口高亮
- **机械臂**：设备信息、程序集、坐标系条目
- **程序树**：每个程序条目下展开分组与指令节点，详情列显示类型、位姿、信号等
- 程序与指令数据由 `RobotDeviceProgramData::syncArmProgramData` 同步，bundle JSON 仅存于程序根节点元数据，不在详情列展示

---

## 6. 手眼标定

<!-- 📷 插图：标定参数页或操作页（棋盘格预览） -->
![手眼标定](bin/resource/docs/images/05-hand-eye.png)

> **插图占位**：`bin/resource/docs/images/05-hand-eye.png`  
> 建议：标定板参数 + 图像预览 + 角点检测结果。

- 眼在手上 / 眼在手外
- 棋盘格检测、PnP、Tsai 手眼求解
- 样本管理与结果写入工程包 / 全局默认 Store

位姿文件示例（CSV，单位与界面一致，一般为 mm / 度）：

```text
x,y,z,rx,ry,rz
350.0,120.0,280.0,175.0,5.0,-90.0
```

---

## 7. YOLO 分割与深度点云

<!-- 📷 插图：YOLO 面板 + 视口中的红/绿点云 -->
![YOLO 与点云](bin/resource/docs/images/06-yolo-pointcloud.png)

> **插图占位**：`bin/resource/docs/images/06-yolo-pointcloud.png`  
> 建议：分割预览与三维点云（红=特征，绿=背景）同屏。

- ONNX 分割推理
- 深度图反投影为彩色点云（详见 `bin/resource/docs/depth_to_pointcloud_derivation.md`）
- 特征块可供轨迹规划等后续模块使用

---

## 8. 工程与目录结构

```text
E:\Robot\
├── Robot\                      # 源码与 VS 解决方案
│   ├── Robot.sln
│   ├── RobotView\              # 应用外壳（exe）
│   ├── RobotBackend\           # 核心类型、数据管理器、.jun I/O
│   ├── RobotFrontendBase\      # 主题、菜单、日志、工作区模块接口
│   ├── RobotModelViewer\       # 三维预览功能库
│   ├── RobotDeviceLibrary\     # 设备库功能库
│   ├── RobotHandEyeCalibration\# 手眼标定 / YOLO 功能库
│   ├── RobotPointCloudProcessing\  # 点云处理功能库
│   ├── RobotTpStrategyModule\  # 轨迹规划策略 UI
│   ├── RobotProgramExportModule\   # 程序导出（对话框）
│   ├── RobotKinematics\        # 运动学、程序仿真、坐标系
│   ├── RobotProgramExport\     # 程序导出后端
│   ├── RobotTpStrategy\        # 轨迹规划策略后端
│   ├── RobotOCC\ / RobotPcl\ / RobotRobWork\ / RobotCameraCalibration\
│   ├── README.md               # 解决方案工程索引
│   └── .cursor\rules\          # 项目开发约定
├── bin\
│   ├── x64d\ / x64\            # Debug / Release 输出与 DLL
│   └── resource\
│       ├── docs\               # 文档与插图
│       │   ├── images\         # README 插图（见下方清单）
│       │   └── depth_to_pointcloud_derivation.md
│       └── cursorlog\          # Agent/MSBuild 临时日志（勿提交大日志）
└── SDK\                        # 第三方头文件等（库文件统一在 bin）
```

### 工程分层（依赖自上而下）

| 层 | 工程 | 职责 |
|----|------|------|
| 应用 | RobotView | 主窗口、多文档、菜单路由、模块编排 |
| 功能 | ModelViewer / DeviceLibrary / HandEyeCalibration / PointCloudProcessing / TpStrategyModule / ProgramExportModule | 工作区模块 UI |
| 前端基础 | FrontendBase | 模块接口、主题、日志、数据管理器树 |
| 领域后端 | Kinematics / RobWork / OCC / Pcl / CameraCalibration / TpStrategy / ProgramExport | 算法与适配 |
| 公共后端 | Backend | 数据管理器、路径、.jun、设置 |

运行产物：

- Debug：`E:\Robot\bin\x64d\RobotView.exe`
- Release：`E:\Robot\bin\x64\RobotView.exe`

---

## 9. 插图文件清单（待补齐）

将截图放入 `E:\Robot\bin\resource\docs\images\`，文件名与上文引用一致：

| 文件名 | 建议拍摄内容 |
|--------|----------------|
| `01-main-workspace.png` | 主界面全貌 |
| `02-multi-document.png` | 多文档标签切换 |
| `03-scene-compass.png` | 模型选中与移动罗盘 |
| `04-device-program.png` | 机械臂与运动程序 |
| `05-hand-eye.png` | 手眼标定界面 |
| `06-yolo-pointcloud.png` | YOLO + 点云 |

目录中可保留空占位文件；Markdown 预览在图片缺失时会显示裂图图标，属正常现象，补齐截图后即可。

---

## 10. 快速开始

1. 用 Visual Studio 2019（工具集 v142）打开 `Robot\Robot.sln`  
2. 配置 `Debug|x64` 或 `Release|x64`，生成 `RobotView`  
3. 运行对应 `bin\x64(d)\RobotView.exe`（保证 `bin` 下 DLL 齐全）  
4. `Ctrl+N` 新建工程 → 导入模型/点云/URDF → `Ctrl+S` 保存为 `.jun`

---

## 11. 相关文档

| 文档 | 说明 |
|------|------|
| [解决方案工程索引](Robot/README.md) | 各子工程 README 链接与分层说明 |
| [深度点云推导](bin/resource/docs/depth_to_pointcloud_derivation.md) | YOLO 深度反投影原理 |
| [程序导出设计](bin/resource/program_export/ROBOT_EXPORT_DESIGN.md) | 导出 JSON v2 与后处理器 |
| `.cursor/rules/` | 动态库目录、属性停靠、项目分层、Agent 日志路径 |

---

## 12. 开发与 Agent 约定摘要

- **动态库**：链接与运行仅允许 `bin\x64d` / `bin\x64`  
- **属性编辑**：统一走左侧「属性」停靠框  
- **Agent 构建日志**：输出到 `E:\Robot\bin\resource\cursorlog\`，不要写到仓库根目录  
