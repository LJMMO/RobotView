#ifndef _ROBOTMODELVIEWER_OSG_EE_DRAG_CONTROLLER_H_
#define _ROBOTMODELVIEWER_OSG_EE_DRAG_CONTROLLER_H_
#include "RobotExport.h"

#include "simulation/RobotArmFrameSet.h"
#include "ui/osg/RobotOsgBodyFrameCompassFactory.h"

#include <QString>
#include <chrono>
#include <functional>
#include <memory>

#include <osg/Group>
#include <osg/MatrixTransform>
#include <osg/Vec3d>
#include <osg/ref_ptr>

namespace osgViewer
{
class Viewer;
}

class ROBOTMODELVIEWER_API RobotArmDevice;

/// 机械臂末端执行器拖动：在末端显示专用罗盘，拖动后 IK 驱动关节跟随。
class ROBOTMODELVIEWER_API RobotOsgEeDragController
{
public:
    struct ArmSceneFrame
    {
        osg::ref_ptr<osg::MatrixTransform> wrapper;
        osg::ref_ptr<osg::MatrixTransform> displayRoot;
        /// 场景中末端连杆（最后一节），用于罗盘贴合真实视觉位姿。
        osg::ref_ptr<osg::MatrixTransform> eeLink;
    };

    using ArmSceneLookup = std::function<bool(const QString& armId, ArmSceneFrame& outFrame)>;
    using ArmDeviceLookup = std::function<std::shared_ptr<RobotArmDevice>(const QString& armId)>;
    /// 必须按值返回：调用方传入的 frameSet 往往是临时对象，禁止返回指向其内部的指针。
    using ActiveToolFrameLookup = std::function<RobotArmFrameEntry(const QString& armId)>;
    /// commitUi=false：仅刷新三维；true：同步设备参数面板等。
    using JointsAppliedHandler =
        std::function<void(const std::shared_ptr<RobotArmDevice>& arm, bool commitUi)>;

    void setViewer(osgViewer::Viewer* viewer);
    void setOverlayRoot(osg::Group* overlayRoot);
    void setArmSceneLookup(ArmSceneLookup lookup);
    void setArmDeviceLookup(ArmDeviceLookup lookup);
    void setActiveToolFrameLookup(ActiveToolFrameLookup lookup);
    void setJointsAppliedHandler(JointsAppliedHandler handler);

    void attachToArm(const QString& armId);
    void detach();
    void refreshPose();

    bool handleMousePress(int x, int y, int widgetWidth, int widgetHeight);
    bool handleMouseDrag(int x, int y, int widgetWidth, int widgetHeight);
    bool handleMouseRelease(int x, int y, int widgetWidth, int widgetHeight);
    bool isCaptureActive() const { return captureActive_; }
    bool isAttached() const { return !armId_.isEmpty() && gizmoRoot_ != nullptr; }
    QString activeArmId() const { return armId_; }

private:
    enum class DragMode
    {
        None = 0,
        TranslateAxis,
        RotateAxis
    };

    bool beginDrag(RobotBodyFrameCompassPart part, int x, int y, int widgetHeight);
    bool applyTargetMatrix(const osg::Matrixd& targetSceneMm, bool commitUi);
    bool resolveArmFrame(ArmSceneFrame& outFrame) const;
    RobotArmFrameEntry resolveActiveToolFrame() const;
    osg::Matrixd armBaseSceneMatrix(const ArmSceneFrame& frame) const;
    osg::Matrixd currentEeSceneMatrix() const;
    osg::Matrixd gizmoWorldMatrix() const;
    void syncGizmoToArm();
    bool computeDragCandidate(int x, int y, int widgetHeight, osg::Matrixd& outCandidate) const;
    float windowYFromQt(int widgetHeight, int qtY) const;
    RobotBodyFrameCompassPart pickEePart(int x, int y, int widgetHeight) const;
    RobotBodyFrameCompassPart pickEePartByGeometry(float windowX, float windowY) const;
    RobotBodyFrameCompassPart pickEePartByScreen(float windowX, float windowY) const;

    osgViewer::Viewer* viewer_ = nullptr;
    osg::ref_ptr<osg::Group> overlayRoot_;
    osg::ref_ptr<osg::MatrixTransform> gizmoRoot_;
    ArmSceneLookup armSceneLookup_;
    ArmDeviceLookup armDeviceLookup_;
    ActiveToolFrameLookup activeToolFrameLookup_;
    JointsAppliedHandler jointsAppliedHandler_;
    QString armId_;

    bool captureActive_ = false;
    bool rotateUseScreenAngle_ = false;
    DragMode dragMode_ = DragMode::None;
    int rotateAxisIndex_ = 2;
    osg::Vec3d axisWorld_;
    osg::Vec3d originWorld_;
    osg::Vec3d startPosition_;
    osg::Matrixd startMatrix_;
    osg::Matrixd startRotation_;
    osg::Matrixd lastCandidate_;
    osg::Vec3d startPlaneHit_;
    float startWindowX_ = 0.0f;
    float startWindowY_ = 0.0f;
    std::chrono::steady_clock::time_point lastIkTime_{};
    /// 拖动期间锁定 UT，避免查找回调返回临时对象或中途切换工具导致偏置跳变。
    RobotArmFrameEntry dragToolFrame_{};
    bool dragToolFrameValid_ = false;
};

#endif // _ROBOTMODELVIEWER_OSG_EE_DRAG_CONTROLLER_H_
