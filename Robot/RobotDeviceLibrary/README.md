# RobotDeviceLibrary

## 定位

设备库与机器人程序编辑功能模块。

## 类型

- **DynamicLibrary (DLL)**，实现 `RobotWorkspaceModule`
- 输出：`E:\Robot\bin\x64(d)\RobotDeviceLibrary.dll`

## 职责

- 机械臂/设备导入（URDF）、参数与 RobWork 模型状态
- **坐标系**：`RobotArmFrameSet`（UF/UT），SetUserFrame / SetToolFrame 指令
- 程序树：P2P / LIN / CIRC、逻辑指令（Wait / On / Off / Call）、分组与子程序
- 程序集 `RobotArmProgramSet`、多程序切换
- 与视口联动：运动指令轨迹点、选中指令 → 属性面板
- **数据管理器同步**：`RobotDeviceProgramData::syncArmProgramData` 注册机械臂、程序、坐标系、指令树
- 触发程序导出：`exportProgramRequested` → 外壳打开导出对话框

## 依赖

- `RobotFrontendBase`
- `RobotBackend`
- `RobotKinematics`

## 目录结构

```
inc/ui/      RobotDeviceLibraryModule、RobotArmParamsPanel、RobotDeviceProgramData
src/ui/
```

## 模块接口

- 类：`RobotDeviceLibraryModule`
- 中心页：设备参数与程序树（`RobotArmParamsPanel`）
- 与 `RobotModelViewer` 联动：点位、指令属性、仿真播放

## 数据管理器

`syncArmProgramData` 在机械臂下写入：

```
机械臂
└── 程序（bundle JSON 存于根节点元数据）
    ├── 程序条目（Main / Sub…）
    │   ├── 分组 / 指令节点（类型、位姿、信号等详情）
    └── 坐标系条目（UF/UT）
```

## 相关文档

- [解决方案索引](../README.md)
- [RobotProgramExportModule](../RobotProgramExportModule/README.md)
- [RobotKinematics](../RobotKinematics/README.md)
