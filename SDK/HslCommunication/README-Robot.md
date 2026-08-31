# HslCommunication — Robot 集成说明

版本 **7.0.1**（开源 LGPL）。Robot 仅使用 **Modbus TCP** 与 **Siemens S7** 驱动，经 Sidecar 网关 `RobotCommGateway.exe` 暴露 JSON RPC / Push。

## 目录（精简后）

| 路径 | 用途 |
|------|------|
| `HslCommunication_NetStandard/` | NetStandard 2.0 工程（Link Net45 源码） |
| `HslCommunication_Net45/` | 源文件；Robot 当前通过 MSBuild 编译此工程 |
| `HslCommunication.snk` | 强名称签名 |
| `packages/` | Newtonsoft.Json 12.0.2（Net45 依赖） |
| `docs/Chinese.md` | LGPL 许可证说明（**必须保留**） |
| `docs/ModbusTcp.md` | Modbus 参考 |
| `docs/Siemens.md` | Siemens S7 参考 |
| `build.ps1` | 一键 Release 编译并拷贝 DLL |

## 编译

```powershell
cd E:\Robot\SDK\HslCommunication
.\build.ps1
```

产物默认拷贝至 `E:\Robot\bin\resource\comm_gateway\HslCommunication.dll`。  
网关工程 `E:\Robot\Tools\RobotCommGateway\` 引用 `HslCommunication_Net45\bin\Release\HslCommunication.dll`。

## 部署

托管程序 **不** 放入 `bin/x64(d)/`，仅：

```
E:\Robot\bin\resource\comm_gateway\
  RobotCommGateway.exe
  HslCommunication.dll
  Newtonsoft.Json.dll
  gateway.defaults.json
```

## LGPL 义务

- 保留 `docs/Chinese.md` 与上游 LICENSE
- 若修改 HSL 源码并分发，须按 LGPL 公开修改部分
- 禁止将修改后的 HSL 以闭源形式单独再分发

## 精简记录

- 精简日期：2026-08-26
- 保留约 **400** 个源文件（自 1384 删除约 950+）
- 删除：Java / Python / Net35 / TestProject / Demo / WinForms Controls 等非 Robot 所需内容
- 重建验证：`build.ps1` Release 通过
