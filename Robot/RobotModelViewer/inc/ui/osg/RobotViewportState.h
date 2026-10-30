#ifndef _ROBOTMODELVIEWER_VIEWPORT_STATE_H_
#define _ROBOTMODELVIEWER_VIEWPORT_STATE_H_
#include "RobotExport.h"

#include <QMetaType>

/// 轨迹球操纵器的可序列化快照（观察中心 + 旋转 + 距离）。
struct RobotViewportState
{
    double centerX = 0.0;
    double centerY = 0.0;
    double centerZ = 0.0;
    double rotationX = 0.0;
    double rotationY = 0.0;
    double rotationZ = 0.0;
    double rotationW = 1.0;
    double distance = 1.0;
    bool valid = false;
};

/// 视场撤销合并策略：连续滚轮缩放可合并为一步，拖拽/工具栏视图为独立步骤。
enum class RobotViewportUndoMerge
{
    Discrete = 0,
    Continuous = 1,
};
Q_DECLARE_METATYPE(RobotViewportState)

#endif
