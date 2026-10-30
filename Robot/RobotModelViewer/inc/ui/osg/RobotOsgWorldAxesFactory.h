#ifndef _ROBOTVIEW_OSG_WORLD_AXES_FACTORY_H_
#define _ROBOTVIEW_OSG_WORLD_AXES_FACTORY_H_
#include "RobotExport.h"

#include <osg/Group>
#include <osg/MatrixTransform>
#include <osg/ref_ptr>

// OSG 无独立 WorldAxes 节点；常用 osg::Shape(Cylinder/Cone) 或 osgManipulator::TranslateAxisDragger 默认线框几何。
osg::ref_ptr<osg::Group> createWorldAxes(
    float axisLength = 80.0f,
    bool showX = true,
    bool showY = true,
    bool showZ = true);

/// 轨迹点轴：参考几何长度（mm），实际显示由 setWorldAxesUniformScale 缩放。
constexpr float kRobotWaypointAxisReferenceLengthMm = 40.0f;
/// 轨迹点轴随视距缩放的下限 / 上限（mm）。
constexpr float kRobotWaypointAxisLengthMinMm = 12.0f;
constexpr float kRobotWaypointAxisLengthMaxMm = 96.0f;

extern const char kRobotWaypointAxesScaleNodeName[];

/// 带缩放节点的轨迹点坐标轴（轴 + 原点球），初始为参考长度。
osg::ref_ptr<osg::MatrixTransform> createScalableWorldAxes(
    float referenceAxisLengthMm = kRobotWaypointAxisReferenceLengthMm);

/// 视距越大轴越长、越近越短；结果 clamp 到 [min, max]。
float computeWaypointAxisLengthFromCameraDistance(double cameraDistanceMm);

void setWorldAxesUniformScale(
    osg::MatrixTransform* scaleNode,
    float axisLengthMm,
    float referenceAxisLengthMm = kRobotWaypointAxisReferenceLengthMm);

#endif // _ROBOTVIEW_OSG_WORLD_AXES_FACTORY_H_
