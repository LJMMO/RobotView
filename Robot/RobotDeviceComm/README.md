# RobotDeviceComm

设备通讯后端领域库：信号图模型、Sidecar 网关客户端、虚拟↔物理绑定引擎。

## 依赖

- `RobotBackend`
- Qt Core / Network

## 运行时

网关可执行文件与 HSL 依赖位于 `E:\Robot\bin\resource\comm_gateway\`，由 `RobotAppPaths::bundledCommGatewayDir()` 解析。

## 主要类型

- `RobotSignalGraph` — 会话、物理点、虚拟信号、绑定、`canvasLayout`（JSON 序列化）
- `RobotCommSession` — 通讯会话；Modbus 含 `RobotCommRole`（Client / Server）
- `RobotVirtualSignal` — 虚拟信号；含 `RobotVirtualSignalOrigin`（Program / Manual）、`dataType`、`description`
- `RobotSignalCanvasNodeLayout` — 画板节点坐标（`objectId`、`kind`、`position`）
- `RobotCommGatewayClient` — 启动 Sidecar、`QProcess` 守护、JSON RPC（17840）+ 单路 Push（17841，订阅 `*` 接收全部点）
- `RobotSignalBindingEngine` — 仿真 / 影子 / 联控模式 IO 调度

## 数据模型（JSON）

持久化路径：`.jun` → `comm/signal_graph.json`（`RobotJunProject::commEntry()`）。

### 会话 `RobotCommSession`

| 字段 | 说明 |
|------|------|
| `role` | `"client"` / `"server"`（缺省 `client`，旧工程兼容） |
| `driver` | `modbus_tcp` / `siemens_s7` |
| `host` | Modbus **客户端**远端地址；服务端可空 |
| `port` | 客户端远端端口 / **服务端监听端口** |
| `station` | Modbus 站号 |
| `plcType` | S7 PLC 类型（仅 S7） |

- **Modbus TCP 客户端**：Robot 作 Master，`ModbusTcpNet.ConnectServer()`
- **Modbus TCP 服务端**：Robot 作 Slave，`ModbusTcpServer.ServerStart(port)`，读写会话内 DataBuffer
- **Siemens S7**：仅客户端

### 虚拟信号 `RobotVirtualSignal`

| 字段 | 说明 |
|------|------|
| `origin` | `"program"` / `"manual"`（缺省 `program`） |
| `sourceRef` | 程序引用路径（Program 时只读） |
| `dataType` | 手动信号可选类型 |
| `description` | 说明 |

### 画板布局 `canvasLayout`

```json
{
  "canvasLayout": [
    { "objectId": "vs-uuid", "kind": "virtual", "position": { "x": 40, "y": 80 } },
    { "objectId": "ep-uuid", "kind": "endpoint", "position": { "x": 420, "y": 120 } },
    { "objectId": "sess-uuid", "kind": "session", "position": { "x": 400, "y": 40 } }
  ]
}
```

`kind`：`virtual` | `endpoint` | `session`

## 网关 RPC（首版）

行分隔 JSON：`ping`、`connect`、`disconnect`、`read`、`write`、`subscribe`、`syncSubscriptions`、`unsubscribe`。

- **syncSubscriptions**：一次 RPC 同步全部物理点订阅，并返回初始快照；轮询侧对 int16/线圈做块读，按会话并行。
- **Push**：客户端发送 `*` 订阅全部变化；批量变化时 payload 含 `batch` 数组。

### connect（含 role）

```json
{
  "method": "connect",
  "sessionId": "...",
  "driver": "modbus_tcp",
  "role": "client",
  "host": "192.168.1.10",
  "port": 502,
  "station": 1
}
```

`role`: `"client"` | `"server"`。Server 时 `host` 可省略，`port` 为监听端口。

Push payload：`{"endpointId":"...","value":...,"ts":"..."}`

## 集成点

- `RobotDeviceLibraryModule` — 持有客户端与绑定引擎，信号 Dock、画板、`.jun` 读写
- `RobotProgramSimulator::setLogicIoHandler` — Wait/On/Off 联控
- `RobotAppPaths::bundledCommGatewayDir()` / `bundledCommGatewayExecutablePath()`
- `RobotJunProject::commEntry()` → `comm/signal_graph.json`

## 验收用例

1. **Client 回归**：Modbus 客户端连接真实/仿真 PLC，读写物理点，Push 订阅更新
2. **Server 联调**：Modbus 服务端监听端口，Modbus Poll 读写线圈/寄存器，Robot 物理点值同步
3. **role JSON**：旧工程无 `role` 字段打开后默认为 Client，保存后写入 `role`
4. **canvasLayout**：画板关闭后 `signal_graph.json` 含节点坐标，重开工程布局恢复
5. **Manual 虚拟信号**：手动创建信号在程序扫描后仍保留，`origin=manual` 不被覆盖
