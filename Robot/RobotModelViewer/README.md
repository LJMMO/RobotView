# RobotModelViewer

## 定位

三维预览与场景编辑功能模块。

## 类型

- **DynamicLibrary (DLL)**，实现 `RobotWorkspaceModule`
- 输出：`E:\Robot\bin\x64(d)\RobotModelViewer.dll`

## 职责

- OSG 三维视口、模型加载与渲染（场景单位 **mm**）
- 机械臂可视化、末端拖拽、程序仿真播放
- 左侧统一「**属性**」面板（`RobotOsgModelPropertiesPanel`）
  - 点位、逻辑指令、Call、SetUserFrame / SetToolFrame 等属性页
- 左侧「**数据管理器**」停靠（`RobotDataManagerWidget`）
- CAD 特征拾取、Solid 编辑、轨迹规划面板
- 视口选中 ↔ 数据管理器 / 属性面板联动

## 依赖

- `RobotFrontendBase`
- `RobotBackend`
- `RobotKinematics`、`RobotOCC`、`RobotPcl`（按需）

## 目录结构

```
inc/ui/              模块入口、视口、工具栏
inc/ui/osg/          OSG 场景与交互控制器
inc/ui/properties/   属性页（RobotPropertyPage 派生）
inc/io/              点云 PLY 读写
src/
```

## 模块接口

- 类：`RobotModelViewerModule`
- 中心页：OSG 视口
- 停靠：属性、数据管理器、程序/轨迹相关面板（部分默认隐藏）

## 约定

所有可编辑对象属性必须通过左侧「属性」停靠框展示，不得在其它面板内嵌重复表单。详见 [properties-dock.mdc](../.cursor/rules/properties-dock.mdc)。

## 相关文档

- [解决方案索引](../README.md)
- [RobotFrontendBase](../RobotFrontendBase/README.md)
- [RobotKinematics](../RobotKinematics/README.md)
