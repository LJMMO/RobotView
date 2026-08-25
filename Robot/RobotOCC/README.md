# RobotOCC

## 定位

OpenCASCADE (OCCT) 领域后端，负责 CAD/B-Rep 相关能力。

## 类型

- **DynamicLibrary (DLL)**
- 输出：`E:\Robot\bin\x64(d)\RobotOCC.dll`

## 职责

- CAD 模型导入（STEP / IGES / STL / OBJ 等）与网格化
- 可编辑实体、面/边拾取
- OCCT 工作区与 solid 存储

## 依赖

- `RobotBackend`
- OCCT SDK（头文件 `SDK/`，链接库统一在 `bin/x64(d)/`）

## 目录结构

```
inc/part/    边、面、网格
inc/solid/   实体与工作区
src/
```

## 依赖关系

```
RobotModelViewer / RobotTpStrategyModule → RobotOCC → RobotBackend
```

## 相关文档

- [解决方案索引](../README.md)
