#ifndef _ROBOTVIEW_OSG_VIEW_PROJECTION_H_
#define _ROBOTVIEW_OSG_VIEW_PROJECTION_H_
#include "RobotExport.h"

#include <osg/Camera>
#include <osg/Vec3d>

struct ROBOTMODELVIEWER_API RobotOsgWorldRay
{
    osg::Vec3d origin;
    osg::Vec3d direction;
};

bool ROBOTMODELVIEWER_API projectWorldToWindow(osg::Camera* camera, const osg::Vec3d& worldPoint, osg::Vec3d& windowPoint);

double ROBOTMODELVIEWER_API computeWorldUnitsPerPixelAtPoint(
    osg::Camera* camera,
    const osg::Vec3d& worldPoint,
    int viewportHeight);

bool ROBOTMODELVIEWER_API computeScreenAxisDragDelta(
    osg::Camera* camera,
    const osg::Vec3d& axisOrigin,
    const osg::Vec3d& axisDirection,
    float startWindowX,
    float startWindowY,
    float currentWindowX,
    float currentWindowY,
    int viewportHeight,
    double& deltaAlongAxis);

bool ROBOTMODELVIEWER_API computeScreenPlaneDragDelta(
    osg::Camera* camera,
    const osg::Vec3d& planeOrigin,
    float startWindowX,
    float startWindowY,
    float currentWindowX,
    float currentWindowY,
    int viewportHeight,
    osg::Vec3d& deltaWorld);

bool ROBOTMODELVIEWER_API computeWindowRay(
    osg::Camera* camera,
    float windowX,
    float windowY,
    RobotOsgWorldRay& ray);

bool ROBOTMODELVIEWER_API intersectRayPlane(
    const RobotOsgWorldRay& ray,
    const osg::Vec3d& planePoint,
    const osg::Vec3d& planeNormal,
    osg::Vec3d& intersection);

bool ROBOTMODELVIEWER_API dragPointAlongAxis(
    const RobotOsgWorldRay& ray,
    const osg::Vec3d& axisOrigin,
    const osg::Vec3d& axisDirection,
    osg::Vec3d& pointOnAxis);

#endif // _ROBOTVIEW_OSG_VIEW_PROJECTION_H_
