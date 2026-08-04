#ifndef _ROBOTMODELVIEWER_OSG_SCENE_UNITS_H_
#define _ROBOTMODELVIEWER_OSG_SCENE_UNITS_H_
#include "RobotExport.h"

// OSG 三维视口场景坐标系：1 单位 = 1 mm（与 OCCT/CAD 导入模型一致）。
// 后端运动学、点云算法等仍使用 SI 米；进入 OSG 前需调用 metersToScene()。
namespace RobotOsgSceneUnits
{
constexpr double kUnitsPerMeter = 1000.0;
constexpr double kMetersPerUnit = 0.001;
constexpr const char* kUnitLabel = "mm";

inline double metersToScene(double meters)
{
    return meters * kUnitsPerMeter;
}

inline float metersToSceneF(float meters)
{
    return meters * static_cast<float>(kUnitsPerMeter);
}

inline double sceneToMeters(double sceneUnits)
{
    return sceneUnits * kMetersPerUnit;
}

// 视口默认尺度（mm）
constexpr double kDefaultViewDistanceMm = 120.0;
constexpr double kMinViewDistanceMm = 10.0;
constexpr float kWorldAxisLengthMm = 80.0f;
}

#endif // _ROBOTMODELVIEWER_OSG_SCENE_UNITS_H_
