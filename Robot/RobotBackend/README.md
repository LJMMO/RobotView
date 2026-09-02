# RobotBackend

## 定位

后端基础动态库，全解决方案的公用中立服务层。

## 类型

- **DynamicLibrary (DLL)**
- 输出：`E:\Robot\bin\x64(d)\RobotBackend.dll`

## 职责

- 核心类型与数学（`Pose6d`、`RobotTransform3d` 等）
- 消息总线 `RobotMessageBus`（topic 寻址、线程亲和、录制回放、可插拔传输）
- 全局数据管理器 `RobotDataManager` 与 `RobotDataObject`
- 对象展示辅助：`robotDataKindLabel`、`robotDataObjectDisplaySummary`
- 工程包读写（`.jun` / `RobotJunProject`）
- 应用设置、路径、日志、设备抽象
- 场景模型后端数据结构

## 依赖

- Qt Core / Gui（无 Qt Widgets、无 OSG）

## 目录结构

```
inc/
  core/      基础类型与数学
  data/      数据管理器、RobotDataObject
  msg/       消息总线：信封、总线、邮箱、编解码、录制回放、传输
  io/        工程包、压缩、日志
  app/       设置与路径
  model/     场景模型后端
  device/    设备抽象
src/         与 inc 对应
```

## 消息总线（`inc/msg/`）

| 类型 | 职责 |
|------|------|
| `RobotMessageEnvelope` | 信封：`topic` / `seq` / `tsUtcNs` / `sourceModuleId` / `schemaVersion` / `payload` |
| `RobotMessageTopics` | topic 常量与录制白名单 |
| `RobotMessageBus` | `publish` / `subscribe`（`/` 分段通配）；publish 可从任意线程调用 |
| `RobotMessageMailbox` | 跨线程投递：`moodycamel::ConcurrentQueue` 存数据 + 单次唤醒 + 一次取空 |
| `RobotPropertyPayload` / `RobotPropertySelection` | 类型擦除载荷与 `tryGet<T>()` |
| `RobotPayloadCodec` | 载荷 ↔ JSON 注册表，录制回放与跨进程的前置 |
| `RobotMessageRecorder` / `RobotMessagePlayer` | JSON Lines 追加写盘，按 `tsUtcNs` 回放；快照复用 `.jun` |
| `RobotMessageTransport` | 可插拔传输接口，含进程内 loopback 实现 |
| `RobotNngMessageTransport` | NNG `pub0` / `sub0` 跨进程传输 |
| `RobotMessageBridge` | 总线 ↔ 传输：topic 白名单、序列化、远端来源打标 |

跨进程接入由环境变量开启：`ROBOT_BUS_PUBLISH_URL`、`ROBOT_BUS_SUBSCRIBE_URLS`（逗号分隔）。
未设置时总线纯进程内运行，不建立任何 socket。

流量分层红线：A 控制/事件全走总线；B 数据流批量走；C 渲染与鼠标输入永不走总线。

### 传输选型现状

- **NNG**（已落地，MIT）：`nng.dll` / `nng.lib` 位于 `E:\Robot\bin\x64(d)\`，头文件 `SDK/nng/include`。
  同机 `ipc://`，跨机改 `tcp://` 即可。req/rep 覆盖 pull 语义。
- **Zenoh**（待评估）：远程 HMI 与多机场景的候选，自带路由器。当前需求未触发，暂不引入。
- **iceoryx2**（待评估）：点云、深度图等同机大数据零拷贝的候选。当前点云仍走进程内直连，暂不引入。

## 依赖关系

```
RobotBackend  ← 所有后端库、RobotFrontendBase
```

## 构建

- 配置：`Debug|x64` / `Release|x64`
- 工具集：v142，C++17

## 相关文档

- [解决方案索引](../README.md)
- [产品介绍](../../README.md)
