# 消息总线传输层评估（阶段 5）

本文档记录远程多客户端与大数据跨进程传输的方案评估结论，供后续迭代参考。

## 远程 HMI / 多机：Zenoh vs NNG 直连

| 维度 | NNG `tcp://`（已落地） | Eclipse Zenoh（待引入） |
|------|------------------------|-------------------------|
| 部署 | 无 broker，pub/sub 与 req/rep 点对点 | 可选 zenohd 路由器，支持 P2P 与 routed |
| 延迟 | 同机 IPC < 20 µs（1 KB）；TCP 环回视网络栈而定 | Wi-Fi / 4G 场景文献报告优于 DDS，P2P 约 10–16 µs 量级 |
| 多客户端 | 多个 sub dial 同一 pub 即可；无内置鉴权 | 内置命名空间、路由、访问控制扩展点 |
| 与现有代码 | `RobotNngMessageTransport` + 网关 NNG RPC 已集成 | 需新增 dll 入 `bin/x64(d)`，替换或并联 Bridge |
| 建议 | **短期**：远程 HMI 继续用 NNG TCP + 应用层 topic 白名单 | **中期**：多机 >3 节点、需 WAN 路由时再引 Zenoh |

**鉴权与断线**：当前 Bridge 对远端消息打 `remote:` 来源前缀并重放本地总线；生产环境应在 Bridge 前增加 TLS（NNG 支持）与 topic 级 ACL。断线重连由 NNG dial 后台重试承担，Bridge 层无需额外状态机。

## 点云 / 深度图：iceoryx2 零拷贝

| 维度 | 现状（进程内） | iceoryx2（评估） |
|------|----------------|------------------|
| 路径 | `processedCloudReady` 等 Tier-2 载荷走 ID 引用 + `RobotDataManager` | 共享内存 loan 样本，亚微秒级同机传输 |
| 序列化 | 不走 JSON 总线 | 仅传「就绪 + 内存句柄/槽位 ID」通知 |
| 依赖 | 无 | Apache-2.0，产生原生 dll，须入 `bin/x64(d)` |
| 建议 | **保持**：点云仍 C 层/直连，不进 pub/sub JSON | **触发条件**：拆独立点云进程且单帧 >10 MB 成为瓶颈时再 PoC |

## 结论

- **阶段 5 已交付**：NNG 替换手写 TCP JSON（网关 RPC/Push + 总线 Bridge）。
- **Zenoh / iceoryx2**：写入路线图，不在本阶段引入 dll；以本文档为评审基线。
