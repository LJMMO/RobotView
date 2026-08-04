#include "ui/osg/RobotOsgViewProjection.h"

#include <cmath>

#include <osg/Matrix>

namespace
{
    bool isNearlyZero(double value)
    {
        return std::abs(value) < 1e-9;
    }

    const osg::Viewport* cameraViewport(osg::Camera* camera)
    {
        return camera ? camera->getViewport() : nullptr;
    }
}

bool projectWorldToWindow(osg::Camera* camera, const osg::Vec3d& worldPoint, osg::Vec3d& windowPoint)
{
    const osg::Viewport* viewport = cameraViewport(camera);
    if (!viewport || viewport->width() <= 0.0 || viewport->height() <= 0.0)
    {
        return false;
    }

    const osg::Matrixd viewProjection = camera->getViewMatrix() * camera->getProjectionMatrix();
    const osg::Vec4d clip = osg::Vec4d(worldPoint, 1.0) * viewProjection;
    if (isNearlyZero(clip.w()))
    {
        return false;
    }

    const double invW = 1.0 / clip.w();
    const double normalizedX = clip.x() * invW;
    const double normalizedY = clip.y() * invW;
    windowPoint.x() = viewport->x() + (normalizedX + 1.0) * 0.5 * viewport->width();
    windowPoint.y() = viewport->y() + (normalizedY + 1.0) * 0.5 * viewport->height();
    windowPoint.z() = clip.z() * invW;
    return true;
}

double computeWorldUnitsPerPixelAtPoint(
    osg::Camera* camera,
    const osg::Vec3d& worldPoint,
    int viewportHeight)
{
    if (!camera || viewportHeight <= 0)
    {
        return 1.0;
    }

    osg::Vec3d eye;
    osg::Vec3d center;
    osg::Vec3d up;
    camera->getViewMatrixAsLookAt(eye, center, up);

    const double distance = (worldPoint - eye).length();
    if (distance <= 1e-6)
    {
        return 1.0;
    }

    double fovy = 45.0;
    double aspectRatio = 1.0;
    double zNear = 0.0;
    double zFar = 0.0;
    if (!camera->getProjectionMatrixAsPerspective(fovy, aspectRatio, zNear, zFar))
    {
        fovy = 45.0;
    }

    const double worldHeightAtDistance =
        2.0 * distance * std::tan(osg::DegreesToRadians(fovy * 0.5));
    return worldHeightAtDistance / static_cast<double>(viewportHeight);
}

bool computeScreenAxisDragDelta(
    osg::Camera* camera,
    const osg::Vec3d& axisOrigin,
    const osg::Vec3d& axisDirection,
    float startWindowX,
    float startWindowY,
    float currentWindowX,
    float currentWindowY,
    int viewportHeight,
    double& deltaAlongAxis)
{
    deltaAlongAxis = 0.0;
    if (!camera)
    {
        return false;
    }

    osg::Vec3d axisDir = axisDirection;
    if (axisDir.length2() < 1e-12)
    {
        return false;
    }
    axisDir.normalize();

    osg::Vec3d startWindow;
    osg::Vec3d axisEndWindow;
    if (!projectWorldToWindow(camera, axisOrigin, startWindow) ||
        !projectWorldToWindow(camera, axisOrigin + axisDir, axisEndWindow))
    {
        return false;
    }

    const double screenAxisX = axisEndWindow.x() - startWindow.x();
    const double screenAxisY = axisEndWindow.y() - startWindow.y();
    const double screenAxisLength = std::sqrt(screenAxisX * screenAxisX + screenAxisY * screenAxisY);
    if (screenAxisLength < 1e-6)
    {
        return false;
    }

    const double pixelDeltaAlongAxis =
        ((static_cast<double>(currentWindowX) - static_cast<double>(startWindowX)) * screenAxisX +
         (static_cast<double>(currentWindowY) - static_cast<double>(startWindowY)) * screenAxisY) /
        screenAxisLength;

    const double worldUnitsPerPixel =
        computeWorldUnitsPerPixelAtPoint(camera, axisOrigin, viewportHeight);
    deltaAlongAxis = pixelDeltaAlongAxis * worldUnitsPerPixel;
    return true;
}

bool computeScreenPlaneDragDelta(
    osg::Camera* camera,
    const osg::Vec3d& planeOrigin,
    float startWindowX,
    float startWindowY,
    float currentWindowX,
    float currentWindowY,
    int viewportHeight,
    osg::Vec3d& deltaWorld)
{
    deltaWorld.set(0.0, 0.0, 0.0);
    if (!camera || viewportHeight <= 0)
    {
        return false;
    }

    const osg::Matrixd inverseView = osg::Matrix::inverse(camera->getViewMatrix());
    osg::Vec3d cameraRight = osg::Vec3d(1.0, 0.0, 0.0) * inverseView;
    osg::Vec3d cameraUp = osg::Vec3d(0.0, 1.0, 0.0) * inverseView;
    if (cameraRight.length2() < 1e-12 || cameraUp.length2() < 1e-12)
    {
        return false;
    }
    cameraRight.normalize();
    cameraUp.normalize();

    const double mouseDeltaX = static_cast<double>(currentWindowX) - static_cast<double>(startWindowX);
    const double mouseDeltaY = static_cast<double>(currentWindowY) - static_cast<double>(startWindowY);
    const double worldUnitsPerPixel =
        computeWorldUnitsPerPixelAtPoint(camera, planeOrigin, viewportHeight);

    deltaWorld = cameraRight * (mouseDeltaX * worldUnitsPerPixel) +
                 cameraUp * (mouseDeltaY * worldUnitsPerPixel);
    return true;
}

bool computeWindowRay(
    osg::Camera* camera,
    float windowX,
    float windowY,
    RobotOsgWorldRay& ray)
{
    if (!camera)
    {
        return false;
    }

    const osg::Viewport* viewport = camera->getViewport();
    if (!viewport || viewport->width() <= 0.0 || viewport->height() <= 0.0)
    {
        return false;
    }

    // 与 projectWorldToWindow 一致：clip = world * view * projection
    const osg::Matrixd inverseProjectionView = osg::Matrixd::inverse(
        camera->getViewMatrix() * camera->getProjectionMatrix());

    const double normalizedX =
        (static_cast<double>(windowX) - viewport->x()) / viewport->width() * 2.0 - 1.0;
    const double normalizedY =
        (static_cast<double>(windowY) - viewport->y()) / viewport->height() * 2.0 - 1.0;

    osg::Vec3d nearPoint(normalizedX, normalizedY, -1.0);
    osg::Vec3d farPoint(normalizedX, normalizedY, 1.0);
    nearPoint = nearPoint * inverseProjectionView;
    farPoint = farPoint * inverseProjectionView;

    ray.origin = nearPoint;
    ray.direction = farPoint - nearPoint;
    if (ray.direction.length2() < 1e-12)
    {
        return false;
    }

    ray.direction.normalize();
    return true;
}

bool intersectRayPlane(
    const RobotOsgWorldRay& ray,
    const osg::Vec3d& planePoint,
    const osg::Vec3d& planeNormal,
    osg::Vec3d& intersection)
{
    const double denominator = planeNormal * ray.direction;
    if (isNearlyZero(denominator))
    {
        return false;
    }

    const double distance = (planePoint - ray.origin) * planeNormal / denominator;
    if (distance < 0.0)
    {
        return false;
    }

    intersection = ray.origin + ray.direction * distance;
    return true;
}

bool dragPointAlongAxis(
    const RobotOsgWorldRay& ray,
    const osg::Vec3d& axisOrigin,
    const osg::Vec3d& axisDirection,
    osg::Vec3d& pointOnAxis)
{
    osg::Vec3d axisDir = axisDirection;
    if (axisDir.length2() < 1e-12)
    {
        return false;
    }
    axisDir.normalize();

    osg::Vec3d helper = osg::Vec3d(0.0, 0.0, 1.0);
    if (std::abs(axisDir * helper) > 0.95)
    {
        helper.set(0.0, 1.0, 0.0);
    }

    const osg::Vec3d planeNormal = axisDir ^ helper;
    osg::Vec3d hitPoint;
    if (!intersectRayPlane(ray, axisOrigin, planeNormal, hitPoint))
    {
        helper.set(1.0, 0.0, 0.0);
        const osg::Vec3d alternateNormal = axisDir ^ helper;
        if (!intersectRayPlane(ray, axisOrigin, alternateNormal, hitPoint))
        {
            return false;
        }
    }

    const double axisOffset = (hitPoint - axisOrigin) * axisDir;
    pointOnAxis = axisOrigin + axisDir * axisOffset;
    return true;
}
