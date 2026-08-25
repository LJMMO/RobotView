#include "ui/osg/RobotOsgEeDragController.h"

#include "core/RobotTransform3d.h"
#include "device/RobotArmDevice.h"
#include "simulation/RobotArmFrameKinematics.h"
#include "simulation/RobotArmFrameSet.h"
#include "ui/osg/RobotOsgArticulatedArmBuilder.h"
#include "ui/osg/RobotOsgSceneUnits.h"
#include "ui/osg/RobotOsgViewProjection.h"

#include <algorithm>
#include <array>
#include <cmath>

#include <osgUtil/LineSegmentIntersector>
#include <osgViewer/Viewer>

namespace
{
    constexpr float kDefaultEeCompassLengthMm = 180.0f;
    constexpr double kRotateRadiansPerPixel = 0.01;
    constexpr float kPickSampleOffsets[] = {0.0f, -4.0f, 4.0f, -8.0f, 8.0f};
    constexpr float kScreenPickAxisPixels = 28.0f;
    constexpr float kScreenPickRingPixels = 32.0f;
    // 拖动中 IK/刷臂节流，罗盘每帧跟手。
    constexpr auto kIkInterval = std::chrono::milliseconds(16);

    osg::Vec3d matrixAxisWorld(const osg::Matrixd& matrix, int axisIndex)
    {
        // OSG 行向量约定：局部轴取 transform3x3(e_i, M)。
        osg::Vec3d local(0.0, 0.0, 0.0);
        if (axisIndex >= 0 && axisIndex <= 2)
        {
            local[axisIndex] = 1.0;
        }
        else
        {
            local.z() = 1.0;
        }
        osg::Vec3d axis = osg::Matrixd::transform3x3(local, matrix);
        if (axis.length2() < 1e-12)
        {
            return local;
        }
        axis.normalize();
        return axis;
    }

    osg::Matrixd nodeWorldMatrix(const osg::Node* node)
    {
        if (!node)
        {
            return osg::Matrixd();
        }
        const osg::MatrixList matrices = node->getWorldMatrices();
        if (!matrices.empty())
        {
            return matrices.front();
        }
        if (const auto* mt = dynamic_cast<const osg::MatrixTransform*>(node))
        {
            return mt->getMatrix();
        }
        return osg::Matrixd();
    }

    Pose6d poseFromOsgMatrixSceneMm(const osg::Matrixd& osgMatrix)
    {
        std::array<double, 16> matrix{};
        for (int row = 0; row < 3; ++row)
        {
            for (int col = 0; col < 3; ++col)
            {
                matrix[row * 4 + col] = osgMatrix(col, row);
            }
            matrix[row * 4 + 3] = RobotOsgSceneUnits::sceneToMeters(osgMatrix(3, row));
        }
        matrix[15] = 1.0;
        return RobotTransform3d(matrix).toPose();
    }

    Pose6d tcpInBaseFromSceneMatrix(
        const osg::Matrixd& targetSceneMm,
        const osg::Matrixd& baseSceneMm)
    {
        const osg::Matrixd eeInBaseMm = targetSceneMm * osg::Matrixd::inverse(baseSceneMm);
        return poseFromOsgMatrixSceneMm(eeInBaseMm);
    }

    Pose6d flangeGoalFromTcpInBase(
        const Pose6d& tcpInBase,
        const RobotArmFrameEntry& toolFrame)
    {
        if (toolFrame.id.isEmpty() || toolFrame.kind != RobotArmFrameKind::Tool)
        {
            return tcpInBase;
        }
        return RobotArmFrameKinematics::tcpInBaseToFlangeInBase(tcpInBase, toolFrame);
    }

    float distancePointToSegment2D(
        float px,
        float py,
        float ax,
        float ay,
        float bx,
        float by)
    {
        const float abx = bx - ax;
        const float aby = by - ay;
        const float apx = px - ax;
        const float apy = py - ay;
        const float abLen2 = abx * abx + aby * aby;
        if (abLen2 < 1e-6f)
        {
            return std::sqrt(apx * apx + apy * apy);
        }
        float t = (apx * abx + apy * aby) / abLen2;
        t = std::max(0.0f, std::min(1.0f, t));
        const float dx = px - (ax + abx * t);
        const float dy = py - (ay + aby * t);
        return std::sqrt(dx * dx + dy * dy);
    }
}

void RobotOsgEeDragController::setViewer(osgViewer::Viewer* viewer)
{
    viewer_ = viewer;
}

void RobotOsgEeDragController::setOverlayRoot(osg::Group* overlayRoot)
{
    overlayRoot_ = overlayRoot;
}

void RobotOsgEeDragController::setArmSceneLookup(ArmSceneLookup lookup)
{
    armSceneLookup_ = std::move(lookup);
}

void RobotOsgEeDragController::setArmDeviceLookup(ArmDeviceLookup lookup)
{
    armDeviceLookup_ = std::move(lookup);
}

void RobotOsgEeDragController::setActiveToolFrameLookup(ActiveToolFrameLookup lookup)
{
    activeToolFrameLookup_ = std::move(lookup);
}

void RobotOsgEeDragController::setJointsAppliedHandler(JointsAppliedHandler handler)
{
    jointsAppliedHandler_ = std::move(handler);
}

float RobotOsgEeDragController::windowYFromQt(int widgetHeight, int qtY) const
{
    return static_cast<float>(std::max(widgetHeight - qtY - 1, 0));
}

bool RobotOsgEeDragController::resolveArmFrame(ArmSceneFrame& outFrame) const
{
    if (armId_.isEmpty() || !armSceneLookup_)
    {
        return false;
    }
    return armSceneLookup_(armId_, outFrame);
}

RobotArmFrameEntry RobotOsgEeDragController::resolveActiveToolFrame() const
{
    if (captureActive_ && dragToolFrameValid_)
    {
        return dragToolFrame_;
    }
    if (!activeToolFrameLookup_)
    {
        return RobotArmFrameEntry{};
    }
    RobotArmFrameEntry toolFrame = activeToolFrameLookup_(armId_);
    if (toolFrame.kind != RobotArmFrameKind::Tool)
    {
        toolFrame = RobotArmFrameEntry{};
    }
    return toolFrame;
}

osg::Matrixd RobotOsgEeDragController::armBaseSceneMatrix(const ArmSceneFrame& frame) const
{
    // 与场景图累积一致（OSG：子 * 父），直接取 displayRoot 世界矩阵。
    if (frame.displayRoot)
    {
        return nodeWorldMatrix(frame.displayRoot.get());
    }
    return nodeWorldMatrix(frame.wrapper.get());
}

osg::Matrixd RobotOsgEeDragController::currentEeSceneMatrix() const
{
    ArmSceneFrame frame;
    if (!resolveArmFrame(frame))
    {
        return osg::Matrixd();
    }

    const RobotArmFrameEntry toolFrame = resolveActiveToolFrame();
    const bool hasTool = !toolFrame.id.isEmpty();
    const osg::Matrixd toolInFlangeMm = hasTool
        ? RobotOsgArticulatedArmBuilder::toOsgMatrixSceneMm(
              RobotTransform3d::fromPose(toolFrame.poseInFlange))
        : osg::Matrixd();

    auto applyToolOffset = [&](const osg::Matrixd& flangeSceneMm) -> osg::Matrixd {
        return hasTool ? toolInFlangeMm * flangeSceneMm : flangeSceneMm;
    };

    // 优先用场景末端连杆世界矩阵，再叠 UT 偏置得到 TCP。
    if (frame.eeLink)
    {
        return applyToolOffset(nodeWorldMatrix(frame.eeLink.get()));
    }

    if (!armDeviceLookup_)
    {
        return osg::Matrixd();
    }
    const std::shared_ptr<RobotArmDevice> arm = armDeviceLookup_(armId_);
    if (!arm)
    {
        return osg::Matrixd();
    }

    const Pose6d tcpInBase = hasTool
        ? RobotArmFrameKinematics::toolTcpPoseInBase(arm->endEffectorPose(), toolFrame)
        : arm->endEffectorPose();
    const osg::Matrixd tcpInBaseMm =
        RobotOsgArticulatedArmBuilder::toOsgMatrixSceneMm(RobotTransform3d::fromPose(tcpInBase));
    return tcpInBaseMm * armBaseSceneMatrix(frame);
}

void RobotOsgEeDragController::syncGizmoToArm()
{
    if (!gizmoRoot_)
    {
        return;
    }
    gizmoRoot_->setMatrix(currentEeSceneMatrix());
}

void RobotOsgEeDragController::attachToArm(const QString& armId)
{
    if (armId.isEmpty() || !overlayRoot_)
    {
        detach();
        return;
    }

    if (armId_ == armId && gizmoRoot_)
    {
        syncGizmoToArm();
        return;
    }

    detach();
    armId_ = armId;

    gizmoRoot_ = new osg::MatrixTransform;
    gizmoRoot_->setName("RobotEeCompassRoot");
    gizmoRoot_->setNodeMask(0xffffffffu);
    gizmoRoot_->addChild(createEndEffectorCompass(kDefaultEeCompassLengthMm));
    overlayRoot_->addChild(gizmoRoot_);
    syncGizmoToArm();
}

void RobotOsgEeDragController::detach()
{
    captureActive_ = false;
    dragMode_ = DragMode::None;
    if (overlayRoot_ && gizmoRoot_)
    {
        overlayRoot_->removeChild(gizmoRoot_);
    }
    gizmoRoot_ = nullptr;
    armId_.clear();
    dragToolFrame_ = RobotArmFrameEntry{};
    dragToolFrameValid_ = false;
}

void RobotOsgEeDragController::refreshPose()
{
    if (!captureActive_)
    {
        syncGizmoToArm();
    }
}

osg::Matrixd RobotOsgEeDragController::gizmoWorldMatrix() const
{
    if (!gizmoRoot_)
    {
        return osg::Matrixd();
    }
    const osg::MatrixList matrices = gizmoRoot_->getWorldMatrices();
    if (!matrices.empty())
    {
        return matrices.front();
    }
    return gizmoRoot_->getMatrix();
}

RobotBodyFrameCompassPart RobotOsgEeDragController::pickEePartByGeometry(
    float windowX,
    float windowY) const
{
    if (!viewer_ || !gizmoRoot_ || !overlayRoot_)
    {
        return RobotBodyFrameCompassPart::None;
    }

    osg::Camera* camera = viewer_->getCamera();
    if (!camera)
    {
        return RobotBodyFrameCompassPart::None;
    }

    osg::NodePath gizmoPath;
    if (osg::Node* sceneRoot = viewer_->getSceneData())
    {
        gizmoPath.push_back(sceneRoot);
    }
    gizmoPath.push_back(overlayRoot_.get());
    gizmoPath.push_back(gizmoRoot_.get());

    for (float offsetY : kPickSampleOffsets)
    {
        for (float offsetX : kPickSampleOffsets)
        {
            osgUtil::LineSegmentIntersector::Intersections intersections;
            if (!viewer_->computeIntersections(
                    camera,
                    osgUtil::Intersector::WINDOW,
                    windowX + offsetX,
                    windowY + offsetY,
                    gizmoPath,
                    intersections))
            {
                continue;
            }

            for (const auto& intersection : intersections)
            {
                const RobotBodyFrameCompassPart part =
                    robotEeCompassPartFromNodePath(intersection.nodePath);
                if (part != RobotBodyFrameCompassPart::None)
                {
                    return part;
                }
            }
        }
    }
    return RobotBodyFrameCompassPart::None;
}

RobotBodyFrameCompassPart RobotOsgEeDragController::pickEePartByScreen(
    float windowX,
    float windowY) const
{
    if (!viewer_ || !gizmoRoot_)
    {
        return RobotBodyFrameCompassPart::None;
    }

    osg::Camera* camera = viewer_->getCamera();
    if (!camera)
    {
        return RobotBodyFrameCompassPart::None;
    }

    const osg::Matrixd world = gizmoWorldMatrix();
    const osg::Vec3d origin = world.getTrans();
    osg::Vec3d originWindow;
    if (!projectWorldToWindow(camera, origin, originWindow))
    {
        return RobotBodyFrameCompassPart::None;
    }

    float bestAxisDist = kScreenPickAxisPixels;
    int bestAxis = -1;
    for (int axis = 0; axis < 3; ++axis)
    {
        const osg::Vec3d axisEnd = origin + matrixAxisWorld(world, axis) * kDefaultEeCompassLengthMm;
        osg::Vec3d endWindow;
        if (!projectWorldToWindow(camera, axisEnd, endWindow))
        {
            continue;
        }
        const float dist = distancePointToSegment2D(
            windowX,
            windowY,
            static_cast<float>(originWindow.x()),
            static_cast<float>(originWindow.y()),
            static_cast<float>(endWindow.x()),
            static_cast<float>(endWindow.y()));
        if (dist < bestAxisDist)
        {
            bestAxisDist = dist;
            bestAxis = axis;
        }
    }
    if (bestAxis == 0)
    {
        return RobotBodyFrameCompassPart::AxisX;
    }
    if (bestAxis == 1)
    {
        return RobotBodyFrameCompassPart::AxisY;
    }
    if (bestAxis == 2)
    {
        return RobotBodyFrameCompassPart::AxisZ;
    }

    float bestRingScore = kScreenPickRingPixels;
    int bestRing = -1;
    const float ringRadiusMm = kDefaultEeCompassLengthMm * 0.55f;
    for (int axis = 0; axis < 3; ++axis)
    {
        const osg::Vec3d radialDir = matrixAxisWorld(world, (axis + 1) % 3);
        const osg::Vec3d ringPoint = origin + radialDir * ringRadiusMm;
        osg::Vec3d ringWindow;
        if (!projectWorldToWindow(camera, ringPoint, ringWindow))
        {
            continue;
        }
        const float ringScreenRadius = static_cast<float>(
            std::hypot(ringWindow.x() - originWindow.x(), ringWindow.y() - originWindow.y()));
        if (ringScreenRadius < 10.0f)
        {
            continue;
        }
        const float clickRadius = static_cast<float>(
            std::hypot(windowX - originWindow.x(), windowY - originWindow.y()));
        const float score = std::abs(clickRadius - ringScreenRadius);
        if (score < bestRingScore)
        {
            bestRingScore = score;
            bestRing = axis;
        }
    }
    if (bestRing == 0)
    {
        return RobotBodyFrameCompassPart::RingX;
    }
    if (bestRing == 1)
    {
        return RobotBodyFrameCompassPart::RingY;
    }
    if (bestRing == 2)
    {
        return RobotBodyFrameCompassPart::RingZ;
    }

    return RobotBodyFrameCompassPart::None;
}

RobotBodyFrameCompassPart RobotOsgEeDragController::pickEePart(
    int x,
    int y,
    int widgetHeight) const
{
    const float windowX = static_cast<float>(x);
    const float windowY = windowYFromQt(widgetHeight, y);

    // 屏幕空间拾取优先：末端附近网格密时更稳、更快。
    const RobotBodyFrameCompassPart screenPart = pickEePartByScreen(windowX, windowY);
    if (screenPart != RobotBodyFrameCompassPart::None)
    {
        return screenPart;
    }
    return pickEePartByGeometry(windowX, windowY);
}

bool RobotOsgEeDragController::beginDrag(
    RobotBodyFrameCompassPart part,
    int x,
    int y,
    int widgetHeight)
{
    if (!gizmoRoot_ || part == RobotBodyFrameCompassPart::None)
    {
        return false;
    }

    const osg::Matrixd rawMatrix = gizmoWorldMatrix();
    startPosition_ = rawMatrix.getTrans();
    startRotation_ = osg::Matrixd::rotate(rawMatrix.getRotate());
    // 规范为 OSG 的 R*T，保证后续局部旋转绕罗盘自身轴。
    startMatrix_ = startRotation_ * osg::Matrixd::translate(startPosition_);
    lastCandidate_ = startMatrix_;
    originWorld_ = startPosition_;
    startWindowX_ = static_cast<float>(x);
    startWindowY_ = windowYFromQt(widgetHeight, y);
    rotateUseScreenAngle_ = false;
    lastIkTime_ = std::chrono::steady_clock::time_point{};
    dragToolFrame_ = resolveActiveToolFrame();
    dragToolFrameValid_ = !dragToolFrame_.id.isEmpty();

    if (isBodyFrameCompassRotationPart(part))
    {
        const int axisIndex = bodyFrameCompassRotationAxisIndex(part);
        if (axisIndex < 0 || !viewer_ || !viewer_->getCamera())
        {
            return false;
        }

        dragMode_ = DragMode::RotateAxis;
        rotateAxisIndex_ = axisIndex;
        axisWorld_ = matrixAxisWorld(startMatrix_, axisIndex);

        RobotOsgWorldRay ray;
        if (computeWindowRay(viewer_->getCamera(), startWindowX_, startWindowY_, ray) &&
            intersectRayPlane(ray, originWorld_, axisWorld_, startPlaneHit_))
        {
            osg::Vec3d radial = startPlaneHit_ - originWorld_;
            radial = radial - axisWorld_ * (radial * axisWorld_);
            if (radial.length2() >= 1e-8)
            {
                captureActive_ = true;
                return true;
            }
        }

        rotateUseScreenAngle_ = true;
        captureActive_ = true;
        return true;
    }

    int axisIndex = 0;
    if (part == RobotBodyFrameCompassPart::AxisY)
    {
        axisIndex = 1;
    }
    else if (part == RobotBodyFrameCompassPart::AxisZ)
    {
        axisIndex = 2;
    }
    else if (part != RobotBodyFrameCompassPart::AxisX)
    {
        return false;
    }

    dragMode_ = DragMode::TranslateAxis;
    axisWorld_ = matrixAxisWorld(startMatrix_, axisIndex);
    captureActive_ = true;
    return true;
}

bool RobotOsgEeDragController::applyTargetMatrix(
    const osg::Matrixd& targetSceneMm,
    bool commitUi)
{
    if (!armDeviceLookup_)
    {
        return false;
    }

    ArmSceneFrame frame;
    if (!resolveArmFrame(frame))
    {
        return false;
    }

    std::shared_ptr<RobotArmDevice> arm = armDeviceLookup_(armId_);
    if (!arm)
    {
        return false;
    }

    const osg::Matrixd baseSceneMm = armBaseSceneMatrix(frame);
    // OSG：tipWorld = eeLocal * baseWorld → eeLocal = tipWorld * inv(baseWorld)
    const Pose6d targetTcpInBase = tcpInBaseFromSceneMatrix(targetSceneMm, baseSceneMm);
    const Pose6d flangeGoal = flangeGoalFromTcpInBase(targetTcpInBase, resolveActiveToolFrame());
    QString error;
    if (!arm->computeInverseKinematics(RobotTransform3d::fromPose(flangeGoal), &error, true))
    {
        return false;
    }

    if (jointsAppliedHandler_)
    {
        jointsAppliedHandler_(arm, commitUi);
    }
    return true;
}

bool RobotOsgEeDragController::computeDragCandidate(
    int x,
    int y,
    int widgetHeight,
    osg::Matrixd& outCandidate) const
{
    if (!viewer_)
    {
        return false;
    }

    osg::Camera* camera = viewer_->getCamera();
    if (!camera)
    {
        return false;
    }

    const float windowX = static_cast<float>(x);
    const float windowY = windowYFromQt(widgetHeight, y);
    outCandidate = startMatrix_;

    if (dragMode_ == DragMode::TranslateAxis)
    {
        double deltaAlongAxis = 0.0;
        if (!computeScreenAxisDragDelta(
                camera,
                originWorld_,
                axisWorld_,
                startWindowX_,
                startWindowY_,
                windowX,
                windowY,
                widgetHeight,
                deltaAlongAxis))
        {
            osg::Vec3d planeDelta;
            if (!computeScreenPlaneDragDelta(
                    camera,
                    originWorld_,
                    startWindowX_,
                    startWindowY_,
                    windowX,
                    windowY,
                    widgetHeight,
                    planeDelta))
            {
                return false;
            }
            deltaAlongAxis = planeDelta * axisWorld_;
        }
        outCandidate.setTrans(startPosition_ + axisWorld_ * deltaAlongAxis);
        return true;
    }

    if (dragMode_ == DragMode::RotateAxis)
    {
        double angle = 0.0;
        bool haveAngle = false;
        if (!rotateUseScreenAngle_)
        {
            RobotOsgWorldRay ray;
            osg::Vec3d currentHit;
            if (computeWindowRay(camera, windowX, windowY, ray) &&
                intersectRayPlane(ray, originWorld_, axisWorld_, currentHit))
            {
                osg::Vec3d startRadial = startPlaneHit_ - originWorld_;
                startRadial = startRadial - axisWorld_ * (startRadial * axisWorld_);
                osg::Vec3d currentRadial = currentHit - originWorld_;
                currentRadial = currentRadial - axisWorld_ * (currentRadial * axisWorld_);
                if (startRadial.length2() >= 1e-8 && currentRadial.length2() >= 1e-8)
                {
                    startRadial.normalize();
                    currentRadial.normalize();
                    const double sinAngle = (startRadial ^ currentRadial) * axisWorld_;
                    const double cosAngle = startRadial * currentRadial;
                    angle = std::atan2(sinAngle, cosAngle);
                    haveAngle = true;
                }
            }
        }
        if (!haveAngle)
        {
            angle = static_cast<double>(windowX - startWindowX_) * kRotateRadiansPerPixel;
        }

        osg::Vec3d localAxis(0.0, 0.0, 0.0);
        if (rotateAxisIndex_ >= 0 && rotateAxisIndex_ <= 2)
        {
            localAxis[rotateAxisIndex_] = 1.0;
        }
        else
        {
            localAxis.z() = 1.0;
        }

        // OSG：局部（罗盘自身）轴 → M' = R_local * R0 * T
        outCandidate =
            osg::Matrixd::rotate(angle, localAxis) *
            startRotation_ *
            osg::Matrixd::translate(startPosition_);
        return true;
    }

    return false;
}

bool RobotOsgEeDragController::handleMousePress(
    int x,
    int y,
    int widgetWidth,
    int widgetHeight)
{
    (void)widgetWidth;
    if (!isAttached())
    {
        return false;
    }

    const RobotBodyFrameCompassPart part = pickEePart(x, y, widgetHeight);
    if (part == RobotBodyFrameCompassPart::None)
    {
        return false;
    }
    return beginDrag(part, x, y, widgetHeight);
}

bool RobotOsgEeDragController::handleMouseDrag(
    int x,
    int y,
    int widgetWidth,
    int widgetHeight)
{
    (void)widgetWidth;
    if (!captureActive_ || !gizmoRoot_)
    {
        return false;
    }

    osg::Matrixd candidate;
    if (!computeDragCandidate(x, y, widgetHeight, candidate))
    {
        return true;
    }

    lastCandidate_ = candidate;
    // 罗盘每帧跟手，保证交互流畅。
    gizmoRoot_->setMatrix(candidate);

    const auto now = std::chrono::steady_clock::now();
    if (lastIkTime_.time_since_epoch().count() != 0 && (now - lastIkTime_) < kIkInterval)
    {
        return true;
    }
    lastIkTime_ = now;

    // 拖动中同步三维与关节面板；IK 失败时罗盘仍留在鼠标位置，不回弹抖动。
    applyTargetMatrix(candidate, true);
    return true;
}

bool RobotOsgEeDragController::handleMouseRelease(
    int x,
    int y,
    int widgetWidth,
    int widgetHeight)
{
    (void)widgetWidth;
    const bool handled = captureActive_;
    if (!handled)
    {
        return false;
    }

    osg::Matrixd candidate = lastCandidate_;
    if (x >= 0 && y >= 0)
    {
        computeDragCandidate(x, y, widgetHeight, candidate);
        lastCandidate_ = candidate;
    }

    // 松手：再求一次并提交 UI；成功则以 FK 回贴罗盘。
    if (applyTargetMatrix(candidate, true))
    {
        syncGizmoToArm();
    }
    else
    {
        syncGizmoToArm();
        if (armDeviceLookup_)
        {
            if (std::shared_ptr<RobotArmDevice> arm = armDeviceLookup_(armId_))
            {
                if (jointsAppliedHandler_)
                {
                    jointsAppliedHandler_(arm, true);
                }
            }
        }
    }

    captureActive_ = false;
    dragMode_ = DragMode::None;
    rotateUseScreenAngle_ = false;
    dragToolFrame_ = RobotArmFrameEntry{};
    dragToolFrameValid_ = false;
    return true;
}
