#ifndef _ROBOTMODELVIEWER_OSG_SCENE_UNITS_H_
#define _ROBOTMODELVIEWER_OSG_SCENE_UNITS_H_
#include "RobotExport.h"

// OSG 视口、点云、CAD、机械臂位姿、连杆平移和网格 scale 都是毫米。
namespace RobotOsgSceneUnits
{
constexpr const char* kUnitLabel = "mm";

// 视口默认尺度（mm）
constexpr double kDefaultViewDistanceMm = 120.0;
constexpr double kMinViewDistanceMm = 10.0;
constexpr float kWorldAxisLengthMm = 80.0f;
}

#endif // _ROBOTMODELVIEWER_OSG_SCENE_UNITS_H_
