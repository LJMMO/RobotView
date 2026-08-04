#ifndef _ROBOTVIEW_OSG_VIEWER_WIDGET_H_
#define _ROBOTVIEW_OSG_VIEWER_WIDGET_H_
#include "RobotExport.h"

#include "core/RobotColoredPointCloud.h"
#include "core/RobotTypes.h"
#include "mesh/RobotOcctMeshData.h"
#include "model/RobotWorldFloorGrid.h"
#include "ui/osg/RobotOsgFillDirectionMode.h"
#include "ui/osg/RobotOsgModelEditController.h"
#include "ui/osg/RobotOsgModelEditTool.h"
#include "ui/osg/RobotOsgModelInfo.h"

#include <QList>
#include <QWidget>
#include <QString>
#include <memory>
#include <vector>

class QShowEvent;

namespace osg
{
class Node;
}

class ROBOTMODELVIEWER_API RobotOsgModelRenderDialog;
class ROBOTMODELVIEWER_API RobotOsgModelOperationDialog;
class ROBOTMODELVIEWER_API RobotOsgSolidModelingDialog;
class ROBOTMODELVIEWER_API RobotOsgGlCanvas;
class ROBOTMODELVIEWER_API RobotOsgViewToolbar;
class ROBOTMODELVIEWER_API RobotOsgProgramToolbar;
class ROBOTMODELVIEWER_API RobotOsgSolidModelingToolbar;
class ROBOTKINEMATICS_API RobotDeviceRegistry;
class ROBOTOCC_API RobotOcctWorkspace;

class ROBOTMODELVIEWER_API RobotOsgViewerWidget : public QWidget
{
    Q_OBJECT

public:
    explicit RobotOsgViewerWidget(QWidget* parent = nullptr);
    ~RobotOsgViewerWidget() override;

    bool loadPointCloud(const QString& filePath);
    bool loadPointCloud(const RobotOsgModelLoadOptions& options, QString* errorMessage = nullptr);
    bool displayNode(osg::Node* node, const QString& sourcePath);
    bool displayModel(osg::Node* node, const RobotOsgModelLoadOptions& options);
    bool displayColoredPointCloud(
        const RobotColoredPointCloud& cloud,
        const RobotOsgModelLoadOptions& options);
    bool displayArticulatedArm(const std::shared_ptr<class ROBOTMODELVIEWER_API RobotArmDevice>& arm);
    void updateArticulatedArm(const std::shared_ptr<class ROBOTMODELVIEWER_API RobotArmDevice>& arm);
    bool removeArticulatedArm(const QString& armId);
    void setEeTrajectoryRecording(bool enabled);
    void clearEeTrajectory();
    void setPolishingPathPreview(const std::vector<Pose6d>& posesMeters);
    void clearPolishingPathPreview();
    bool displayPoseWaypoint(
        const QString& id,
        const QString& name,
        const Pose6d& poseMeters,
        const QString& armId = QString());
    bool removePoseWaypoint(const QString& id);
    void setActive(bool active);
    bool hasScene() const;
    QString scenePath() const;
    QList<RobotOsgModelInfo> sceneModels() const;
    QString selectedModelId() const;
    bool selectModelById(const QString& modelId);
    bool removeModelById(const QString& modelId);
    void clearScene();
    void clearSelection();
    bool replaceModelMesh(const QString& modelId, const RobotOcctMeshData& mesh);
    void setModelOperationModeActive(bool active);
    bool isModelOperationModeActive() const;
    void setModelOperationConfig(
        const QString& modelId,
        double primarySize,
        double depth,
        RobotOsgModelEditTool toolType,
        RobotOsgFillDirectionMode fillDirectionMode,
        RobotOsgCutInteractionMode interactionMode);
    void clearVisualHoles(const QString& modelId);
    void applyTheme();
    void setSceneLightingEnabled(bool enabled);
    void setWorldFloorGridParams(const RobotWorldFloorGridParams& params);
    RobotWorldFloorGridParams worldFloorGridParams() const;
    void setDataManager(class ROBOTMODELVIEWER_API RobotDataManager* manager);
    void setOcctWorkspace(RobotOcctWorkspace* workspace);
    void setDeviceRegistry(RobotDeviceRegistry* registry);

public slots:
    void setModelPosition(double x, double y, double z);
    void setModelRotation(double x, double y, double z);

signals:
    void modelSelected(const RobotOsgModelInfo& info);
    void modelSelectionCleared();
    void modelTransformChanged(const RobotOsgModelInfo& info);
    void poseWaypointTransformed(const QString& id, const Pose6d& poseMeters, const QString& armId);
    void poseWaypointSelected(const QString& id);
    void armJointsEdited(const std::shared_ptr<class ROBOTMODELVIEWER_API RobotArmDevice>& arm);
    void sceneModelsChanged();
    /// Solid 建模重建/新建零件等导致工程内容变更。
    void solidModelingEdited();
    void programPlayRequested();
    void programPauseRequested();
    void programStopRequested();

protected:
    void resizeEvent(QResizeEvent* event) override;
    void showEvent(QShowEvent* event) override;

private:
    void setupToolbar();
    void setupProgramToolbar();
    void setupSolidModelingToolbar();
    void activateSolidModelingDrawTool(int toolIndex);
    void updateOverlayGeometry();
    void openModelRenderDialog();
    void openModelOperationDialog();
    void openSolidModelingDialog();

    RobotOsgGlCanvas* canvas_ = nullptr;
    RobotOsgViewToolbar* toolbar_ = nullptr;
    RobotOsgProgramToolbar* programToolbar_ = nullptr;
    RobotOsgSolidModelingToolbar* solidModelingToolbar_ = nullptr;
    RobotOsgModelRenderDialog* modelRenderDialog_ = nullptr;
    RobotOsgModelOperationDialog* modelOperationDialog_ = nullptr;
    RobotOsgSolidModelingDialog* solidModelingDialog_ = nullptr;
    RobotOcctWorkspace* occtWorkspace_ = nullptr;
    RobotDeviceRegistry* deviceRegistry_ = nullptr;
};

#endif // _ROBOTVIEW_OSG_VIEWER_WIDGET_H_
