# RobotView 程序导出架构设计（无 RoboDK）

## 1. 目标

将 RobotView 内部程序数据（`RobotArmProgramSet` / `RobotMotionInstruction`）转换为控制器可执行程序，**不依赖 RoboDK 运行时**。

参考 RoboDK 后处理脚本 `Fanuc_R30iA.py`、`KUKA_KRC4.py` 的**输出语法与指令语义**，在 `bin/resource/program_export/robot_export/` 中重写独立 Python 后处理器。

## 2. 分层架构

```
RobotView 程序树 (C++)
    RobotArmProgramSet
        └── RobotProgramNode (Group / Instruction)
                └── RobotMotionInstruction
                        ↓ IK 求解 (RobotProgramKinematicsResolver)
export_job.json  (schema v2)
                        ↓ run_export.py
robot_export.engine
        ├── fanuc_r30ia.RobotPost  → *.LS
        └── kuka_krc4.RobotPost    → *.src
```

| 层 | 组件 | 职责 |
|----|------|------|
| 源数据 | `RobotKinematics` | 程序树、指令、位姿（米+弧度） |
| 转换 | `RobotProgramExport` (C++) | 展平 Group、映射 op、求 IK、写 JSON |
| 中间表示 | `export_job.json` v2 | 与 RobotView 字段可追溯的导出 IR |
| 代码生成 | `run_export.py` + `robot_export/*` | 驱动后处理器生成控制器文件 |

## 3. RobotView → 导出 op 映射

| `RobotMotionInstructionType` | 导出 `op` | Fanuc 示例 | KUKA 示例 |
|-------------------------------|-----------|------------|-----------|
| P2P | MoveJ | `J P[n] 20% FINE` | `PTP {AXIS: A1 ...}` |
| Linear | MoveL | `L P[n] 500mm/sec FINE` | `LIN {X ..., A ...}` |
| Circular | MoveC | `C P[i] P[j] ...` | `CIRC {...},{...}` |
| Wait | Pause | `WAIT 2.00(sec)` | `WAIT SEC 2.000` |
| On / Off | SetDO | `DO[x]=ON/OFF` | `$OUT[x]=TRUE/FALSE` |
| Call | Call | `CALL SubProg` | `SubProg()` |
| Group | — | 递归展平，不单独导出 | 同左 |

## 4. JSON 架构 v2

完整 JSON Schema：`robot_export_job.schema.json`

### 4.1 顶层结构

```json
{
  "schemaVersion": 2,
  "meta": {
    "exportedAt": "2026-08-21T17:30:00",
    "exporter": "RobotProgramExport/2.0",
    "sourceArmDeviceId": "arm-uuid"
  },
  "robot": {
    "displayName": "Demo Fanuc",
    "axes": 6,
    "axesType": ["R","R","R","R","R","R"]
  },
  "coordinate": {
    "eulerConvention": "fixed_xyz_wpr_deg",
    "frame": { "id": 0, "name": "World", "xyzwpr_mm_deg": [0,0,0,0,0,0] },
    "tool":  { "id": 1, "name": "Tool0",  "xyzwpr_mm_deg": [0,0,0,0,0,0] }
  },
  "postprocessor": {
    "id": "fanuc_r30ia",
    "module": "robot_export.fanuc_r30ia",
    "class": "RobotPost",
    "options": {
      "jointSpeedPercent": 20,
      "linearSpeedMmSec": 500,
      "zoneMm": -1
    }
  },
  "programs": [ ... ]
}
```

### 4.2 程序与指令

```json
{
  "id": "main-program-uuid",
  "name": "Main",
  "isMain": true,
  "instructions": [
    {
      "op": "MoveJ",
      "source": {
        "type": "P2P",
        "name": "Home",
        "path": "0/0",
        "sceneObjectId": "waypoint-uuid"
      },
      "target": {
        "pose": { "xyzwpr_mm_deg": [400, 0, 500, 180, 0, 90] },
        "joints_deg": [0, -30, 45, 0, 75, 0]
      }
    },
    {
      "op": "Pause",
      "source": { "type": "Wait", "name": "Wait1" },
      "pause_ms": 2000
    },
    {
      "op": "SetDO",
      "source": { "type": "On", "name": "GripClose" },
      "signal": { "name": "DO1", "value": 1 }
    },
    {
      "op": "Call",
      "source": { "type": "Call", "name": "Pick" },
      "call": { "programId": "sub-uuid", "programName": "Pick" }
    }
  ]
}
```

### 4.3 坐标约定

- **位置**：毫米（mm），由 C++ 将 `Pose6d` 米单位 ×1000
- **姿态**：固定欧拉 `W,P,R` 度（与 Fanuc 一致；KUKA 输出映射为 `A,B,C`）
- **关节**：度（deg），由 IK 求解后写入
- **源路径 `source.path`**：程序树索引路径，如 `"0/2/1"`，对应 `RobotRobotProgram::pathToString`
- **用户坐标系 `coordinate.frame`**：基座/世界固定 UF，`xyzwpr_mm_deg` 来自 `RobotArmFrameEntry.poseInWorld`
- **工具坐标系 `coordinate.tool`**：**法兰系偏置**（与 Fanuc `UTOOL` 一致），`xyzwpr_mm_deg` 来自 `RobotArmFrameEntry.poseInFlange`；Tool0 恒为 `[0,0,0,0,0,0]`
- **运动目标 `target.pose`**：**当前 UF 下 TCP 位姿**（程序 `instruction.target`，`targetInUserFrame=true`）；C++ 导出 IR 保持 UF 坐标，IK 在内部转换为法兰目标求关节角
- **SetTool 指令**：导出 `toolPose` 为对应 UT 的法兰系 mm 偏置，而非世界坐标

### 4.4 与 v1（RoboDK 桥接）的差异

| 字段 v1 | 字段 v2 |
|---------|---------|
| `version` | `schemaVersion` |
| `robot.postModule` | `postprocessor.module` |
| 扁平 `pose_xyzwpr` | 嵌套 `target.pose` |
| `time_ms` | `pause_ms` |
| 无 | `source` 追溯 RobotView 指令 |
| 依赖 `robodk.Mat` | 直接使用 `xyzwpr_mm_deg` 数组 |

`engine.py` 仍兼容 v1 扁平字段，便于过渡。

## 5. 后处理器注册

`postprocessor_map.json`：

```json
{
  "postprocessors": [
    { "id": "fanuc_r30ia", "module": "robot_export.fanuc_r30ia", "extension": "LS" },
    { "id": "kuka_krc4",   "module": "robot_export.kuka_krc4",   "extension": "src" }
  ]
}
```

C++ `RobotPostProcessorCatalog` 优先读取该注册表；UI 下拉框展示 `displayName`。

## 6. 运行方式

```powershell
python E:\Robot\bin\resource\program_export\run_export.py `
  --job export_job.json `
  --output E:\Robot\export_out `
  --manifest export_manifest.json
```

RobotView 内由 `RobotProgramExportService` 自动调用，无需 `--posts` 参数。

## 7. 扩展新品牌

1. 在 `robot_export/` 新增 `xxx.py`，实现 `RobotPost` 类（`MoveJ/MoveL/MoveC/...`）
2. 在 `postprocessor_map.json` 注册 `id` / `module` / `extension`
3. 无需修改 C++，除非新增导出选项字段

## 8. 后续（P2）

- 程序集全量导出 + Call 链校验
- 异步导出 Worker
- Frame/Tool 从场景对象选取并持久化
- ABB / UR 后处理器移植
