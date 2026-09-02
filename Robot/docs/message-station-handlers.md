# 信息站 Handler 对照表

本文档登记 `RobotMessageHandlerRegistry` 中 topic → handlerId → Service 的绑定关系。  
装配入口：`RobotDocument::setupMessageStation()` → `robotRegisterApplicationHandlers()`。

## 架构

```
前端功能库 publish → RobotMessageBus → RobotMessageStation::dispatch
  → （property/commit/* 可选 Undo 拦截）
  → RobotMessageHandlerRegistry → RobotApplicationServices
  → publish */updated | command/*/result → 前端 UI 刷新
```

业务状态由 `RobotApplicationState` 持有，经各 Service 突变；**禁止**功能库直接写 `deviceRegistry` / `programSet` / `frameSet` / `signalGraph`。

## property/commit/*（ApplicationServices 消费）

| Topic | handlerId | Service 方法 | UI 刷新 topic |
|-------|-----------|--------------|---------------|
| `property/commit/logicInstruction` | `ProgramService.commitLogicInstruction` | `RobotProgramService::commitLogicInstruction` | `program/instruction/updated` |
| `property/commit/callInstruction` | `ProgramService.commitCallInstruction` | `RobotProgramService::commitCallInstruction` | `program/instruction/updated` |
| `property/commit/frameInstruction` | `ProgramService.commitFrameInstruction` | `RobotProgramService::commitFrameInstruction` | `program/instruction/updated` |
| `property/commit/armFrame` | `FrameService.commitArmFrame` | `RobotFrameService::commitArmFrame` | `program/frame/updated` |
| `property/commit/commSession` | `CommService.commitCommSession` | `RobotCommService::commitCommSession` | `comm/session/updated` |
| `property/commit/physicalEndpoint` | `CommService.commitPhysicalEndpoint` | `RobotCommService::commitPhysicalEndpoint` | `comm/endpoint/updated` |
| `property/commit/signalBinding` | `CommService.commitSignalBinding` | `RobotCommService::commitSignalBinding` | `comm/binding/updated` |
| `property/commit/virtualSignal` | `CommService.commitVirtualSignal` | `RobotCommService::commitVirtualSignal` | `comm/virtualSignal/updated` |
| `property/commit/floorGrid` | `SceneService.commitFloorGrid` | `RobotSceneService::commitFloorGrid` | `scene/floorGrid/updated` |
| `property/commit/cadModel` | `SceneService.commitCadModel` | `RobotSceneService::commitCadModel`（透传 payload） | `scene/cadModel/updated` |
| `property/commit/poseWaypoint` | `SceneService.commitPoseWaypointProps` | `RobotSceneService::commitPoseWaypointProps` | `scene/poseWaypoint/props/updated` |

**禁止**功能库订阅 `property/commit/*`（commit 消费者必须在 ApplicationServices）。

## scene/*（Waypoint / Viewport）

| Topic | handlerId | Service 方法 | 刷新 topic |
|-------|-----------|--------------|------------|
| `scene/poseWaypoint/added` | `WaypointService.handleAdded` | `RobotWaypointService::handleAdded` | `scene/poseWaypoint/updated` |
| `scene/poseWaypoint/removed` | `WaypointService.handleRemoved` | `RobotWaypointService::handleRemoved` | `scene/poseWaypoint/updated` |
| `scene/poseWaypoint/transformed` | `WaypointService.handleTransformed` | `RobotWaypointService::handleTransformed` | `scene/poseWaypoint/updated` |
| `scene/viewport/changed` | `ViewportService.commitViewportChanged` | `RobotViewportService::commitViewportChanged` | `scene/viewport/updated` |

## device/arm/*

| Topic | handlerId | Service 方法 |
|-------|-----------|--------------|
| `device/arm/*/jointsEdited` | `ArmService.commitJointState` | `RobotArmService::commitJointState` → `device/arm/{id}/updated` |

## program/playback/*（SimulationService 消费）

| Topic | handlerId | Service 方法 |
|-------|-----------|--------------|
| `program/playback/play` | `SimulationService.play` | `RobotSimulationService::handlePlay` |
| `program/playback/pause` | `SimulationService.pause` | `RobotSimulationService::handlePause` |
| `program/playback/stop` | `SimulationService.stop` | `RobotSimulationService::handleStop` |
| `program/playback/speed` | `SimulationService.speed` | `RobotSimulationService::handleSpeed` |

## command/tp/*、command/handeye/*、command/import/*

| Topic | handlerId | Service / 说明 |
|-------|-----------|----------------|
| `command/tp/appendPolishingTrajectory/request` | `TpStrategyService.appendPolishingTrajectory` | `RobotTpStrategyService`（Document 注入 append handler） |
| `command/tp/previewPath/request` | `TpStrategyService.previewPath` | 发布 `command/tp/previewPath/result` |
| `command/tp/cadFeaturePick/request\|stop` | ModelViewer 订阅 | CAD 拾取交互 |
| `command/tp/cadFeaturePicked` | TpStrategyModule 订阅 | 拾取结果 |
| `command/handeye/clearPointCloud/request` | ModelViewer / HandEye | 清除点云视图 |
| `command/import/urdf/request` | （待 ArmService 完整实现） | URDF 导入 |

## data/*

| Topic | 发布方 | 订阅方 |
|-------|--------|--------|
| `data/pointcloud/ready` | HandEye / PointCloudProcessing 模块 | ModelViewer |
| `data/pointcloud/removed` | HandEye | ModelViewer |

## 前端允许订阅的白名单

- `property/select/*`（仅 ModelViewer 属性宿主）
- `*/updated`、`*/ready`（只读 UI 刷新）
- `device/arm/*/ready|updated|removed|…`（视口/属性适配）
- `scene/*`（地板/CAD/点位/视口刷新）
- `program/instruction/updated`、`program/frame/updated`
- `comm/*/updated`
- `command/tp/previewPath/result`、`command/tp/cadFeaturePicked`
- `data/pointcloud/ready|removed`

## Undo

- **baseline 采集**：仍由 ModelViewer 属性页 `baselinePayload()` 提供（经 `RobotMessageStation::setPropertyCommitBaselineProvider` 注入）。
- **recordAndPublish**：在 `RobotMessageStation::dispatchEnvelope` 对 `property/commit/*` 统一拦截；二次 dispatch 使用 `__station_commit__` 来源，避免重复录制。
- 视口 / 关节 / 点位等专用 undo 仍在 ModelViewer / DeviceLibrary 经 `RobotUndoManager::pushAndPublish` 发布 scene/command topic。

## 测试

- `TestMessageHandlerRegistry` — Registry dispatch
- `TestProgramServiceCommit` — LogicInstruction Registry → ProgramService → `program/instruction/updated`
- `TestSceneServiceFloorGrid` — FloorGrid commit → `scene/floorGrid/updated`
- `TestWaypointServiceCrud` — poseWaypoint added → `scene/poseWaypoint/updated`
- `TestArmServiceImportRemove` — jointsEdited handler 注册
- `TestTpStrategyCommand` — previewPath request → result

运行：`RobotPropertyFrameworkTest.exe`
