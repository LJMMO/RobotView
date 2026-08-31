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
- **虚实通信**：左侧 Dock「信号」— 挂载树（虚拟信号 / 物理设备 / 绑定）、运行模式、打开画板
- 与视口联动：运动指令轨迹点、选中指令 → 属性面板
- **数据管理器同步**：`RobotDeviceProgramData::syncArmProgramData` 注册机械臂、程序、坐标系、指令树
- 触发程序导出：`exportProgramRequested` → 外壳打开导出对话框

## 依赖

- `RobotFrontendBase`
- `RobotBackend`
- `RobotKinematics`
- `RobotDeviceComm` — 信号图、网关客户端、绑定引擎

## 目录结构

```
inc/ui/      RobotDeviceLibraryModule、RobotArmParamsPanel、RobotDeviceProgramData、RobotSignalPanelWidget、RobotSignalCanvasDialog
src/ui/
```

## 虚实通信（信号 Dock + 画板）

### 左侧「信号」Dock（挂载树）

Dock 标题「信号」，`tabGroup = viewerLeft`，与三维预览属性框同组。**仅展示挂载与状态，不含属性表单**（遵守 properties-dock 规则）。

树结构：

```
信号
├─ 虚拟信号
│  ├─ DO1  [程序:Main/Wait#3]  ●已绑定  val=1
│  └─ Lamp [手动]              ○未绑定
├─ 物理设备
│  └─ PLC-1 (Modbus·客户端·已连接)
│     ├─ M100.0  bool  val=0
│     └─ HR100   int16 val=42
└─ 绑定
   └─ DO1 → M100.0
```

工具栏：

| 按钮 | 行为 |
|------|------|
| 运行模式 | 仿真 / 影子 / 联控 |
| 连接全部 | 连接所有通讯会话 |
| **打开画板** | 弹出 `RobotSignalCanvasDialog`（非模态） |
| + 通讯 / + 物理点 / + 虚拟信号 | 创建默认对象并选中 → **左侧「属性」** 编辑 |
| 刷新 | 重扫程序虚拟信号 + 刷新 Push 实时值 |

交互：

- 单击树节点 → 对应属性页（会话 / 物理点 / 虚拟信号 / 绑定）
- 双击绑定项 → 打开画板并高亮连线
- Push 值变化 → 更新物理点 `val=` 后缀

### 信号画板弹窗

`RobotSignalCanvasDialog`：非模态弹窗，按 **机械臂方框**（虚拟信号）与 **PLC 会话方框**（物理点）分组展示。

| 布局 | 说明 |
|------|------|
| 左列 armGroup | 方框首行机械臂名，以下每行一条虚拟信号（左输入 / 右输出端口） |
| 右列 sessionGroup | 方框首行 PLC 会话名，以下每行一个物理点 |
| 方框 | 整体可拖动；位置写入 `canvasLayout`（`armGroup` / `sessionGroup`） |

| 操作 | 行为 |
|------|------|
| 输出端口拖到输入端口 | 创建绑定（虚拟→物理 或 物理→虚拟） |
| 选中连线 + Delete | 删除绑定 |
| 点击信号行 | 打开对应属性页 |
| 拖动方框 | 连线跟随；500ms debounce 自动保存布局 |
| 关闭弹窗 | 保存 `canvasLayout` 到信号图 |

### 虚拟信号来源

- **程序扫描**：自各机械臂程序 `Wait/On/Off` 的 `actionSignal` 按 `armId+name` upsert；`origin=Program`
- **手动创建**：Dock「+虚拟信号」→ 属性页选所属机械臂、名称、类型；`origin=Manual`，扫描不覆盖

### 属性编辑

通讯 / 物理点 / 虚拟信号 / 绑定 **全部** 在左侧「属性」框（`RobotComm*PropertyPage`、`RobotVirtualSignalPropertyPage`），经 `RobotDocument::connectModules()` 信号转发。

### 持久化

- `.jun` 内 `comm/signal_graph.json`（`RobotJunProject::commEntry()`）
- 含 `canvasLayout`（画板节点坐标）

### 网关

Sidecar：`E:\Robot\bin\resource\comm_gateway\RobotCommGateway.exe`（Modbus TCP 客户端/服务端 + Siemens S7 客户端）

## 模块接口

- 类：`RobotDeviceLibraryModule`
- 中心页：设备参数与程序树（`RobotArmParamsPanel`）
- 与 `RobotModelViewer` 联动：点位、指令属性、仿真播放

## 数据管理器

`syncArmProgramData` / `syncCommDataManager` 在机械臂与通讯分支写入：

```
机械臂
└── 程序（bundle JSON 存于根节点元数据）
    ├── 程序条目（Main / Sub…）
    │   ├── 分组 / 指令节点（类型、位姿、信号等详情）
    └── 坐标系条目（UF/UT）

通讯
├── 会话
├── 物理点（会话子节点）
├── 虚拟信号
└── 绑定
```

## 验收用例

1. **Modbus 客户端**：新建 Modbus 会话 → 属性选「客户端」→ 填主机/端口 → 连接 → 物理点读写与 Push 值更新
2. **Modbus 服务端**：属性选「服务端」→ 填监听端口 → 连接 → 外部 Modbus Poll 读写本地寄存器映射
3. **挂载树**：虚拟（程序+手动）、物理点、绑定状态与 `val=` 实时显示
4. **画板**：打开画板 → 虚拟↔物理连线 → 关闭 `.jun` 重开，布局与绑定仍在
5. **属性隔离**：名称/地址/绑定/虚拟信号编辑 **仅** 在左侧「属性」框，Dock/画板无内嵌表单
6. **联控**：联控模式下 On/Off/Wait 与物理点联动行为与现网一致

## 相关文档

- [解决方案索引](../README.md)
- [RobotDeviceComm](../RobotDeviceComm/README.md)
- [RobotProgramExportModule](../RobotProgramExportModule/README.md)
- [RobotKinematics](../RobotKinematics/README.md)
