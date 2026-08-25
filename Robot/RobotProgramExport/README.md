# RobotProgramExport

## 定位

机器人程序导出**后端**库：将内部程序 IR 转为控制器代码。

## 类型

- **DynamicLibrary (DLL)**
- 输出：`E:\Robot\bin\x64(d)\RobotProgramExport.dll`

## 职责

- `RobotArmProgramSet` + `RobotArmFrameSet` → 导出中间表示（IR）
- IK 解析、导出前校验
- RoboDK 后处理器目录 `RobotPostProcessorCatalog`
- 通过 `QProcess` 调用 Python 运行 `run_export.py`（独立后处理器，无 RoboDK）

## 依赖

- `RobotBackend`
- `RobotKinematics`
- Qt Core（`QProcess`，无 Widgets）

## 目录结构

```
inc/export/    转换器、校验、服务、Python 运行器
src/export/
```

## 运行时资源

| 路径 | 说明 |
|------|------|
| `bin/resource/program_export/` | Python 导出脚本与后处理器 |
| `bin/resource/program_export/robot_export/` | Fanuc / KUKA 独立后处理器 |
| `bin/resource/program_export/ROBOT_EXPORT_DESIGN.md` | 架构与 JSON v2 说明 |

路径由 `RobotAppPaths::programExportResourceDir()` 等提供。

## 导出流程

```
RobotArmProgramSet + FrameSet
  → C++ 转换 + IK
  → export_job.json (schema v2)
  → python run_export.py
  → robot_export.<brand>
  → 控制器程序文件
```

## 指令映射（摘要）

| 内部指令 | 导出 |
|----------|------|
| P2P | MoveJ |
| Linear | MoveL |
| Circular | MoveC |
| Wait | Pause |
| On/Off | setDO |
| Call | 子程序名 |
| SetUserFrame / SetToolFrame | 坐标系切换（视后处理器） |

## 相关文档

- [解决方案索引](../README.md)
- [ROBOT_EXPORT_DESIGN.md](../../bin/resource/program_export/ROBOT_EXPORT_DESIGN.md)
- [RobotProgramExportModule](../RobotProgramExportModule/README.md)
