#ifndef _ROBOTVIEW_OSG_TRACKBALL_MANIPULATOR_H_
#define _ROBOTVIEW_OSG_TRACKBALL_MANIPULATOR_H_
#include "RobotExport.h"

#include <osgGA/TrackballManipulator>

// 左键留给 Qt 侧模型选中；右键轨迹球旋转（可 360°）；中键拖拽平移观察中心。
class ROBOTMODELVIEWER_API RobotOsgTrackballManipulator : public osgGA::TrackballManipulator
{
public:
    RobotOsgTrackballManipulator();

    // Qt 像素坐标 → 轨迹球旋转（允许越过天顶/天底）
    void rotateDrag(
        float prevX,
        float prevY,
        float currX,
        float currY,
        float viewportWidth,
        float viewportHeight);

    // Qt 像素坐标 → 平移观察中心（与缩放距离联动）
    void panDrag(
        float prevX,
        float prevY,
        float currX,
        float currY,
        float viewportWidth,
        float viewportHeight);

protected:
    bool performMovementLeftMouseButton(const double eventTimeDelta, const double dx, const double dy) override;
    bool performMovementMiddleMouseButton(const double eventTimeDelta, const double dx, const double dy) override;
    bool performMovementRightMouseButton(const double eventTimeDelta, const double dx, const double dy) override;
};

#endif // _ROBOTVIEW_OSG_TRACKBALL_MANIPULATOR_H_
