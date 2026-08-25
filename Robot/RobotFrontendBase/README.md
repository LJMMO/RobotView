# RobotFrontendBase

## 定位

前端基础动态库，提供各功能模块共用的界面基础设施。

## 类型

- **DynamicLibrary (DLL)**
- 输出：`E:\Robot\bin\x64(d)\RobotFrontendBase.dll`

## 职责

- 工作区模块接口 `RobotWorkspaceModule`
- 主题、菜单栏、设置对话框、日志面板
- **数据管理器** `RobotDataManagerWidget`：树形展示 `RobotDataManager` 全部对象
  - 列：名称 / 类型 / 详情；tooltip 展示完整元数据
  - 场景对象选中 → `sceneObjectActivated`（视口联动）
  - 机械臂/程序/指令仅作数据浏览，不跳转设备库
  - 右键：场景对象删除、机械臂删除、场景清空子项
- 输入辅助、通用控件

## 依赖

- `RobotBackend`
- Qt Widgets

## 目录结构

```
inc/ui/      界面与模块接口
src/ui/      RobotDataManagerWidget 等
```

## 依赖关系

```
RobotView → 功能库 → RobotFrontendBase → RobotBackend
```

## 约定

- 新增**跨多个功能**共用的前端控件放本库；仅单一功能使用的控件放在对应功能库。
- 数据管理器 UI 在本库；宿主模块为 `RobotModelViewerModule`（左侧停靠「数据管理器」）。

## 相关文档

- [解决方案索引](../README.md)
- [RobotModelViewer](../RobotModelViewer/README.md)
- [属性停靠约定](../.cursor/rules/properties-dock.mdc)
