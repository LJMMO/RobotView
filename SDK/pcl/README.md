# SDK/pcl — 头文件与配置

本目录只保留 **头文件 / 源码级依赖** 与工程 props；**动态库与导入库不放在这里**。

## 布局

```text
SDK/pcl/
  RobotPcl.props                 # 工程引用：include 指向 SDK，链接/运行指向 bin
  setup_pcl.cmd                  # 下载安装 AllInOne → 部署到 bin → 清理 SDK 二进制
  cleanup_pcl_sdk_binaries.cmd   # 仅「部署到 bin + 清理 SDK 二进制」
  PCL-1.12.1/
    include/pcl-1.12/            # PCL 头文件
    3rdParty/
      Boost/include/             # Boost 头
      Eigen/eigen3/              # Eigen 头（与预编译 PCL 对齐）
      FLANN/include/             # FLANN 头
```

清理脚本会去掉 `bin`/`lib`/`share`/`cmake`、安装器，以及工程未引用的 VTK / Qhull / OpenNI2。

## 动态库位置（唯一合法）

| 配置 | 目录 |
|------|------|
| Debug | `E:\Robot\bin\x64d\` |
| Release | `E:\Robot\bin\x64\` |

`RobotPcl.props` 的 `AdditionalLibraryDirectories` 只指向上述 `bin`（或 `$(RobotRuntimeDir)`）。

链接用到的库（Debug）：`pcl_commond`、`pcl_filtersd`、`pcl_featuresd`、`pcl_kdtreed`、`pcl_searchd`、`pcl_octreed`、`flann_cpp-gd`。

## 重新安装

若需重装 PCL：

```bat
SDK\pcl\setup_pcl.cmd
```

会安装到 `SDK\pcl\PCL-1.12.1`，把 `.dll`/`.lib` 拷到 `bin\x64(d)`，再删除 SDK 内的 `bin`/`lib` 等二进制目录。

若头文件已在、只需再清理一次：

```bat
SDK\pcl\cleanup_pcl_sdk_binaries.cmd
```

## 禁止

- 不要在 `SDK/pcl/**/bin`、`SDK/pcl/**/lib` 再放运行/链接库
- 不要在 `.vcxproj` 里增加指向 `SDK/pcl/.../lib` 的 `AdditionalLibraryDirectories`
