#ifndef _ROBOTVIEW_OSG_MODEL_SELECTION_MANAGER_H_
#define _ROBOTVIEW_OSG_MODEL_SELECTION_MANAGER_H_
#include "RobotExport.h"

#include "ui/osg/RobotOsgBodyFrameCompassFactory.h"
#include "ui/osg/RobotOsgModelInfo.h"
#include "ui/osg/RobotOsgSceneModelData.h"

#include <functional>

#include <osg/Group>
#include <osg/MatrixTransform>
#include <osg/StateSet>
#include <osg/Vec3d>
#include <osg/ref_ptr>

namespace osgViewer
{
class Viewer;
}

class ROBOTMODELVIEWER_API RobotOsgModelSelectionManager
{
public:
    enum class PickTarget
    {
        None = 0,
        Model
    };

    struct PickHit
    {
        PickTarget target = PickTarget::None;
        RobotOsgSceneModelData* modelData = nullptr;
        RobotBodyFrameCompassPart compassPart = RobotBodyFrameCompassPart::None;
    };

    using CompassAttachParentResolver =
        std::function<osg::Group*(RobotOsgSceneModelData*, osg::MatrixTransform*)>;

    void setViewer(osgViewer::Viewer* viewer);
    void setContentRoot(osg::Group* contentRoot);
    void setCompassAttachParentResolver(CompassAttachParentResolver resolver);

    PickHit pickAt(int x, int y, int widgetHeight) const;

    void selectModel(RobotOsgSceneModelData* modelData, osg::MatrixTransform* transform);
    void clearSelection();

    bool handleCompassMousePress(int x, int y, int widgetWidth, int widgetHeight);
    bool handleCompassMouseDrag(int x, int y, int widgetWidth, int widgetHeight);
    bool handleCompassMouseRelease(int x, int y, int widgetWidth, int widgetHeight);
    bool isCompassCaptureActive() const { return compassCaptureActive_; }

    void setModelPosition(const osg::Vec3d& position);
    void setModelRotation(const osg::Vec3d& rotation);
    void setModelTransformSyncHandler(const std::function<void(RobotOsgSceneModelData*)>& handler);
    void setInteractionEnabled(bool enabled);
    bool interactionEnabled() const { return interactionEnabled_; }

    RobotOsgSceneModelData* selectedModel() const { return selectedModel_.get(); }
    osg::MatrixTransform* selectedTransform() const { return selectedTransform_.get(); }
    RobotOsgModelInfo selectedModelInfo() const;

private:
    enum class CompassDragMode
    {
        None = 0,
        TranslateAxis,
        RotateAxis
    };

    void applyHighlight(bool highlighted);
    void showBodyFrameCompass();
    void hideBodyFrameCompass();
    osg::Group* resolveCompassAttachParent() const;
    osg::Matrixd compassWorldMatrix() const;
    bool beginCompassDrag(RobotBodyFrameCompassPart part, int x, int y, int widgetHeight);
    void applyCompassMatrix(const osg::Matrixd& matrix);
    float windowYFromQt(int widgetHeight, int qtY) const;

    osgViewer::Viewer* viewer_ = nullptr;
    osg::ref_ptr<osg::Group> contentRoot_;
    osg::ref_ptr<RobotOsgSceneModelData> selectedModel_;
    osg::ref_ptr<osg::MatrixTransform> selectedTransform_;
    osg::ref_ptr<osg::Group> compassAttachParent_;
    osg::ref_ptr<osg::StateSet> savedHighlightStateSet_;
    std::function<void(RobotOsgSceneModelData*)> transformSyncHandler_;
    CompassAttachParentResolver compassAttachParentResolver_;
    bool interactionEnabled_ = true;

    bool compassCaptureActive_ = false;
    bool compassRotateUseScreenAngle_ = false;
    CompassDragMode compassDragMode_ = CompassDragMode::None;
    int compassRotateAxisIndex_ = 2;
    osg::Vec3d compassAxisWorld_;
    osg::Vec3d compassOriginWorld_;
    osg::Vec3d compassStartPosition_;
    osg::Matrixd compassStartMatrix_;
    osg::Matrixd compassStartRotation_;
    osg::Vec3d compassStartPlaneHit_;
    float compassStartWindowX_ = 0.0f;
    float compassStartWindowY_ = 0.0f;
};

#endif // _ROBOTVIEW_OSG_MODEL_SELECTION_MANAGER_H_
