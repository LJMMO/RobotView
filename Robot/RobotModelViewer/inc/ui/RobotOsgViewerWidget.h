#ifndef _ROBOTVIEW_OSG_VIEWER_WIDGET_H_

#define _ROBOTVIEW_OSG_VIEWER_WIDGET_H_

#include "RobotExport.h"



#include "core/RobotColoredPointCloud.h"

#include "core/RobotTransform3d.h"

#include "core/RobotTypes.h"

#include "mesh/RobotOcctMeshData.h"

#include "model/RobotWorldFloorGrid.h"

#include "simulation/RobotArmFrameSet.h"

#include "ui/osg/RobotOsgModelInfo.h"

#include "ui/osg/RobotViewportState.h"



#include <QHash>

#include <QList>

#include <QWidget>

#include <QString>

#include <functional>

#include <memory>

#include <vector>



class QShowEvent;



namespace osg

{

class Node;

}



class ROBOTMODELVIEWER_API RobotOsgModelRenderDialog;

class ROBOTMODELVIEWER_API RobotOsgGlCanvas;

class ROBOTMODELVIEWER_API RobotOsgViewToolbar;

class ROBOTMODELVIEWER_API RobotOsgProgramToolbar;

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

    void setPolishingPathPreview(

        const std::vector<Pose6d>& posesMm,

        bool showAxisX = true,

        bool showAxisY = true,

        bool showAxisZ = true,

        bool showPathLines = true);

    void clearPolishingPathPreview();

    void setCadFeaturePickMode(int pickKind, const QString& modelId = QString(), bool continuous = false);

    bool displayPoseWaypoint(

        const QString& id,

        const QString& name,

        const Pose6d& poseMm,

        const QString& armId = QString());

    int displayPoseWaypoints(

        const std::vector<QString>& ids,

        const std::vector<QString>& names,

        const std::vector<Pose6d>& posesMm,

        const QString& armId);

    int removePoseWaypoints(const std::vector<QString>& ids);

    bool removePoseWaypoint(const QString& id);

    void setActive(bool active);

    bool hasScene() const;

    QString scenePath() const;

    QList<RobotOsgModelInfo> sceneModels() const;

    QHash<QString, RobotTransform3d> modelShapeToWorldSceneMm() const;

    QString selectedModelId() const;

    bool selectModelById(const QString& modelId);

    bool removeModelById(const QString& modelId);

    bool setModelVisible(const QString& modelId, bool visible);

    void clearScene();

    void clearSelection();

    bool replaceModelMesh(const QString& modelId, const RobotOcctMeshData& mesh);

    void applyTheme();

    void setSceneLightingEnabled(bool enabled);

    void setWorldFloorGridParams(const RobotWorldFloorGridParams& params);

    RobotWorldFloorGridParams worldFloorGridParams() const;

    void setDataManager(class ROBOTMODELVIEWER_API RobotDataManager* manager);

    void setOcctWorkspace(RobotOcctWorkspace* workspace);

    void setDeviceRegistry(RobotDeviceRegistry* registry);

    void setActiveFrameSetProvider(std::function<RobotArmFrameSet()> provider);

    bool updatePoseWaypointPose(

        const QString& id,

        const Pose6d& poseMm,

        const QString& armId = QString());



    void applyViewportState(const RobotViewportState& state);

    void setUndoRedoState(bool canUndo, bool canRedo, const QString& undoText, const QString& redoText);



public slots:

    void setModelPosition(double x, double y, double z);

    void setModelRotation(double x, double y, double z);



signals:

    void modelSelected(const RobotOsgModelInfo& info);

    void modelSelectionCleared();

    void modelTransformChanged(const RobotOsgModelInfo& info);

    void poseWaypointTransformed(const QString& id, const Pose6d& poseMm, const QString& armId);

    void poseWaypointTransformGestureEnded(

        const QString& id,

        const Pose6d& beforePoseMm,

        const Pose6d& afterPoseMm,

        const QString& armId);

    void poseWaypointSelected(const QString& id);

    void armJointsEdited(const std::shared_ptr<class ROBOTMODELVIEWER_API RobotArmDevice>& arm);

    void armJointsGestureEnded(

        const QString& armId,

        const std::vector<double>& beforeJoints,

        const std::vector<double>& afterJoints);

    void viewportGestureEnded(

        const RobotViewportState& before,

        const RobotViewportState& after,

        RobotViewportUndoMerge merge = RobotViewportUndoMerge::Discrete);

    void undoRequested();

    void redoRequested();

    void sceneModelsChanged();

    void programPlayRequested();

    void programPauseRequested();

    void programStopRequested();

    void programPlaybackSpeedChanged(double speed);

    void cadFeatureEdgePicked(const QString& modelId, int edgeIndex);

    void cadFeatureFacePicked(const QString& modelId, int faceIndex);



protected:

    void resizeEvent(QResizeEvent* event) override;

    void showEvent(QShowEvent* event) override;



private:

    void setupToolbar();

    void setupProgramToolbar();

    void updateOverlayGeometry();

    void openModelRenderDialog();

    void performViewportEdit(const std::function<void()>& edit);



    RobotOsgGlCanvas* canvas_ = nullptr;

    RobotOsgViewToolbar* toolbar_ = nullptr;

    RobotOsgProgramToolbar* programToolbar_ = nullptr;

    RobotOsgModelRenderDialog* modelRenderDialog_ = nullptr;

    RobotOcctWorkspace* occtWorkspace_ = nullptr;

    RobotDeviceRegistry* deviceRegistry_ = nullptr;

};



#endif // _ROBOTVIEW_OSG_VIEWER_WIDGET_H_

