# RobWork（Robot 项目）

遵循「统一动态库目录」规则：`.dll` / `.lib` **只**在 `E:\Robot\bin`，SDK 仅保留头文件。

## 布局

| 内容 | 位置 |
|------|------|
| RobWork 头文件 | `SDK/robwork/include`、`SDK/robwork/ext` |
| Boost 头文件 | `SDK/robwork/boost/include/boost-1_82` |
| 链接 + 运行（RobWork / Boost） | Debug → `E:\Robot\bin\x64d\`，Release → `E:\Robot\bin\x64\` |

`SDK/robwork` 下**不得**再放置 `bin/`、`lib/` 或 Boost 的 dll/lib。

## 工程接入

[`RobotRobWork.props`](RobotRobWork.props)：

- Include：`SDK/robwork/include`、`ext`、`boost/include`
- `AdditionalLibraryDirectories`：仅 `$(RobotRuntimeDir)`（即 `bin\x64(d)\`）
- 可用性：以 `bin\x64(d)\sdurw_core(d).lib` 是否存在为准

## 保留库（位于 bin）

RobWork：core / math / common / kinematics / models / geometry / loaders / invkin / trajectory / pathplanning / proximity / proximitystrategies + pqp / yaobi；运行时另含 graphics、sensor 及 proximitystrategies 插件。

Boost：system / filesystem / serialization / thread / chrono / date_time / program_options；运行时另含 atomic、wserialization。

## 新增 / 更换二进制

将对应 `.dll` 与导入库 `.lib` **直接复制到** `E:\Robot\bin\x64d\` 或 `E:\Robot\bin\x64\`，不要写入本 SDK 目录。
