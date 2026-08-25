# RobotRobWork

## 定位

RobWork 适配层，为运动学后端提供 FK/IK 等能力封装。

## 类型

- **DynamicLibrary (DLL)**
- 输出：`E:\Robot\bin\x64(d)\RobotRobWork.dll`

## 职责

- 将 `RobotArmDevice` 与 RobWork 模型对接
- 封装正/逆运动学、路径相关 RobWork API
- 隔离 RobWork SDK 头文件与链接细节

## 依赖

- `RobotBackend`
- SDK/robwork（头文件在 `SDK/robwork/include`，**链接库仅** `bin/x64(d)/`）

## 目录结构

```
inc/robwork/   适配接口
src/robwork/
```

## 依赖关系

```
RobotKinematics → RobotRobWork → RobotBackend
```

## 相关文档

- [解决方案索引](../README.md)
- [动态库目录约定](../.cursor/rules/unified-bin-libs.mdc)
