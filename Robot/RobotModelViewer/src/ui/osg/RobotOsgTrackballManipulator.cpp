#include "ui/osg/RobotOsgTrackballManipulator.h"

#include <algorithm>
#include <cmath>

namespace
{
    // 相对 NDC 位移的旋转增益；略低于 OSG 默认，拖动更稳。
    constexpr float kOrbitGain = 0.85f;
    // 平移：屏幕位移映射到观察平面，与相机距离成比例。
    constexpr float kPanScaleFactor = 0.45f;

    void toNormalizedCoords(
        float x,
        float y,
        float viewportWidth,
        float viewportHeight,
        float& outNx,
        float& outNy)
    {
        const float width = std::max(viewportWidth, 1.0f);
        const float height = std::max(viewportHeight, 1.0f);
        outNx = (2.0f * x / width) - 1.0f;
        outNy = 1.0f - (2.0f * y / height);
    }

    void toNormalizedDelta(
        float prevX,
        float prevY,
        float currX,
        float currY,
        float viewportWidth,
        float viewportHeight,
        float& outDx,
        float& outDy)
    {
        float prevNx = 0.0f;
        float prevNy = 0.0f;
        float currNx = 0.0f;
        float currNy = 0.0f;
        toNormalizedCoords(prevX, prevY, viewportWidth, viewportHeight, prevNx, prevNy);
        toNormalizedCoords(currX, currY, viewportWidth, viewportHeight, currNx, currNy);
        outDx = currNx - prevNx;
        outDy = currNy - prevNy;
    }
}

RobotOsgTrackballManipulator::RobotOsgTrackballManipulator()
    : osgGA::TrackballManipulator()
{
    // 自由轨迹球：可绕过天顶/天底，支持完整 360° 观察。
    setVerticalAxisFixed(false);
    setAllowThrow(false);
    setWheelZoomFactor(0.12);
}

void RobotOsgTrackballManipulator::rotateDrag(
    float prevX,
    float prevY,
    float currX,
    float currY,
    float viewportWidth,
    float viewportHeight)
{
    if (viewportWidth <= 0.0f || viewportHeight <= 0.0f)
    {
        return;
    }

    float prevNx = 0.0f;
    float prevNy = 0.0f;
    float currNx = 0.0f;
    float currNy = 0.0f;
    toNormalizedCoords(prevX, prevY, viewportWidth, viewportHeight, prevNx, prevNy);
    toNormalizedCoords(currX, currY, viewportWidth, viewportHeight, currNx, currNy);
    if (std::abs(currNx - prevNx) < 1.0e-8f && std::abs(currNy - prevNy) < 1.0e-8f)
    {
        return;
    }

    rotateTrackball(prevNx, prevNy, currNx, currNy, kOrbitGain);
}

void RobotOsgTrackballManipulator::panDrag(
    float prevX,
    float prevY,
    float currX,
    float currY,
    float viewportWidth,
    float viewportHeight)
{
    if (viewportWidth <= 0.0f || viewportHeight <= 0.0f)
    {
        return;
    }

    float dx = 0.0f;
    float dy = 0.0f;
    toNormalizedDelta(prevX, prevY, currX, currY, viewportWidth, viewportHeight, dx, dy);
    if (std::abs(dx) < 1.0e-8f && std::abs(dy) < 1.0e-8f)
    {
        return;
    }

    const float distance = static_cast<float>(std::max(getDistance(), 1.0e-3));
    const float scale = -kPanScaleFactor * distance;
    panModel(dx * scale, dy * scale, 0.0f);
}

bool RobotOsgTrackballManipulator::performMovementLeftMouseButton(
    const double eventTimeDelta,
    const double dx,
    const double dy)
{
    (void)eventTimeDelta;
    (void)dx;
    (void)dy;
    return false;
}

bool RobotOsgTrackballManipulator::performMovementMiddleMouseButton(
    const double eventTimeDelta,
    const double dx,
    const double dy)
{
    (void)eventTimeDelta;
    (void)dx;
    (void)dy;
    return false;
}

bool RobotOsgTrackballManipulator::performMovementRightMouseButton(
    const double eventTimeDelta,
    const double dx,
    const double dy)
{
    // Qt 路径走 rotateDrag；此处保留 OSG 事件队列兼容。
    return osgGA::OrbitManipulator::performMovementLeftMouseButton(eventTimeDelta, dx, dy);
}
