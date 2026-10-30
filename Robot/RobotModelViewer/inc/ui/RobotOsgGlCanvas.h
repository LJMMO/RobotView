#ifndef _ROBOTVIEW_OSG_GL_CANVAS_H_

#define _ROBOTVIEW_OSG_GL_CANVAS_H_

#include "RobotExport.h"



#include "core/RobotColoredPointCloud.h"

#include "core/RobotTypes.h"

#include "mesh/RobotOcctMeshData.h"

#include "model/RobotWorldFloorGrid.h"

#include "ui/osg/RobotOsgArticulatedArmBuilder.h"

#include "ui/osg/RobotOsgEeDragController.h"

#include "ui/osg/RobotOsgModelRenderManager.h"

#include "ui/osg/RobotOsgModelSelectionManager.h"

#include "ui/osg/RobotViewportState.h"



#include "core/RobotTransform3d.h"



#include <QColor>

#include <QHash>

#include <QList>

#include <QString>

#include <QOpenGLWidget>

#include <QPoint>



#include <memory>

#include <vector>

#include <osg/Group>

#include <osg/LightSource>

#include <osg/MatrixTransform>

#include <osg/ref_ptr>

#include <osg/Vec3d>



namespace osg

{

class Geode;

class Geometry;

class Node;

}



namespace osgViewer

{

class Viewer;

}



class ROBOTMODELVIEWER_API RobotArmDevice;

class RobotOcctWorkspace;

class ROBOTKINEMATICS_API RobotDeviceRegistry;

class ROBOTMODELVIEWER_API RobotOsgCadFeaturePickController;



class ROBOTMODELVIEWER_API RobotOsgGlCanvas : public QOpenGLWidget

{

    Q_OBJECT



public:

    enum class StandardView

    {

        Front = 0,

        Back,

        Left,

        Right,

        Top,

        Bottom,

        IsoFrontRight,

        IsoBackLeft

    };



    explicit RobotOsgGlCanvas(QWidget* parent = nullptr);

    ~RobotOsgGlCanvas() override;



    bool loadPointCloud(const QString& filePath);

    bool loadPointCloud(const RobotOsgModelLoadOptions& options, QString* errorMessage = nullptr);

    bool displayNode(osg::Node* node, const QString& sourcePath);

    bool displayModel(osg::Node* node, const RobotOsgModelLoadOptions& options, bool notifySceneChange = true);

    bool displayColoredPointCloud(

        const RobotColoredPointCloud& cloud,

        const RobotOsgModelLoadOptions& options);

    bool displayArticulatedArm(const std::shared_ptr<RobotArmDevice>& arm);

    void updateArticulatedArm(const std::shared_ptr<RobotArmDevice>& arm);

    bool removeArticulatedArm(const QString& armId);

    void setEeTrajectoryRecording(bool enabled);

    void clearEeTrajectory();

    /// 打磨路径预览：poses 平移为毫米，与场景一致，显示时不再缩放。

    void setPolishingPathPreview(

        const std::vector<Pose6d>& posesMm,

        bool showAxisX = true,

        bool showAxisY = true,

        bool showAxisZ = true,

        bool showPathLines = true);

    void clearPolishingPathPreview();

    // poseMm：机械臂基座系末端位姿（mm + °）；若提供 armId 则叠到该臂场景位姿上。

    bool displayPoseWaypoint(

        const QString& id,

        const QString& name,

        const Pose6d& poseMm,

        const QString& armId = QString(),

        bool notifySceneChange = true);

    int displayPoseWaypoints(

        const std::vector<QString>& ids,

        const std::vector<QString>& names,

        const std::vector<Pose6d>& posesMm,

        const QString& armId);

    int removePoseWaypoints(const std::vector<QString>& ids);

    bool updatePoseWaypointPose(

        const QString& id,

        const Pose6d& poseMm,

        const QString& armId = QString());

    void setActiveToolFrameLookup(RobotOsgEeDragController::ActiveToolFrameLookup lookup);

    void setActive(bool active);

    bool hasScene() const;

    QString scenePath() const;



    void setStandardView(StandardView view);

    void zoomView(double factor);

    void frameContent();

    RobotViewportState captureViewportState() const;

    void applyViewportState(const RobotViewportState& state);

    static bool viewportStatesEqual(const RobotViewportState& a, const RobotViewportState& b);

    void setViewerBackgroundColor(const QColor& color);

    void setSceneLightingEnabled(bool enabled);

    void setWorldFloorGridParams(const RobotWorldFloorGridParams& params);

    RobotWorldFloorGridParams worldFloorGridParams() const { return worldFloorGridParams_; }

    QList<RobotOsgModelInfo> sceneModels() const;

    QHash<QString, RobotTransform3d> modelShapeToWorldSceneMm() const;

    QString selectedModelId() const;

    bool selectModelById(const QString& modelId);

    bool removeModelById(const QString& modelId, bool notifySceneChange = true);

    bool setModelVisible(const QString& modelId, bool visible);

    void clearScene();

    void clearSelection();

    void applyModelColor(const QString& modelId, const QColor& color);

    void applyModelTexture(const QString& modelId, const QString& imagePath);

    void clearModelRender(const QString& modelId);

    bool replaceModelMesh(const QString& modelId, const RobotOcctMeshData& mesh);

    void setCadFeaturePickMode(int pickKind, const QString& modelId, bool continuous = false);

    void setDataManager(class ROBOTMODELVIEWER_API RobotDataManager* manager);

    void setOcctWorkspace(RobotOcctWorkspace* workspace);

    RobotOcctWorkspace* occtWorkspace() const { return occtWorkspace_; }

    void setDeviceRegistry(RobotDeviceRegistry* registry);



public slots:

    void setModelPosition(double x, double y, double z);

    void setModelRotation(double x, double y, double z);



signals:

    void modelSelected(const RobotOsgModelInfo& info);

    void modelSelectionCleared();

    void modelTransformChanged(const RobotOsgModelInfo& info);

    /// 轨迹点被罗盘/属性面板改位姿后：pose 为机械臂基座系（mm + °）。

    void poseWaypointTransformed(const QString& id, const Pose6d& poseMm, const QString& armId);

    void poseWaypointTransformGestureEnded(

        const QString& id,

        const Pose6d& beforePoseMm,

        const Pose6d& afterPoseMm,

        const QString& armId);

    /// 末端执行器拖动 IK 后关节已更新，供设备参数面板刷新。

    void armJointsEdited(const std::shared_ptr<RobotArmDevice>& arm);

    void armJointsGestureEnded(

        const QString& armId,

        const std::vector<double>& beforeJoints,

        const std::vector<double>& afterJoints);

    void viewportGestureEnded(

        const RobotViewportState& before,

        const RobotViewportState& after,

        RobotViewportUndoMerge merge = RobotViewportUndoMerge::Discrete);

    void sceneModelsChanged();

    void cadFeatureEdgePicked(const QString& modelId, int edgeIndex);

    void cadFeatureFacePicked(const QString& modelId, int faceIndex);



protected:

    void initializeGL() override;

    void resizeGL(int width, int height) override;

    void paintGL() override;

    void showEvent(QShowEvent* event) override;

    void hideEvent(QHideEvent* event) override;



    void mouseMoveEvent(QMouseEvent* event) override;

    void mousePressEvent(QMouseEvent* event) override;

    void mouseReleaseEvent(QMouseEvent* event) override;

    void keyPressEvent(QKeyEvent* event) override;

    void wheelEvent(QWheelEvent* event) override;



private:

    void setupViewer();

    void setupSceneLighting();

    void applySceneLightingState();

    void beginDisplayBatch();

    void endDisplayBatch();

    void configurePointCloudRendering(osg::Node* node);

    void frameToNode(osg::Node* node);

    osg::Vec3d nextModelPosition(osg::Node* node) const;

    osg::Vec3d contentCenter() const;

    double contentRadius() const;

    void stopViewDrag()

    {

        rightButtonDown_ = false;

        middleButtonDown_ = false;

        unsetCursor();

        if (mouseGrabber() == this)

        {

            releaseMouse();

        }

    }

    void stopRotateDrag()

    {

        stopViewDrag();

    }

    void handleLeftPress(int x, int y);

    void handleLeftDrag(int x, int y);

    void handleLeftRelease(int x, int y);

    osg::MatrixTransform* findModelTransform(RobotOsgSceneModelData* modelData) const;

    void syncSelectedModelToBackend();

    void syncPoseWaypointTransformIfNeeded(const RobotOsgModelInfo& info);

    void updatePoseWaypointAxisScales();

    bool tryWaypointPoseInArmBase(

        const QString& waypointId,

        const QString& armId,

        Pose6d& outPoseMm) const;

    void syncEndEffectorGizmoForSelection(const RobotOsgModelInfo& info);

    void beginViewDrag();

    void endViewDrag();



private:

    osg::Matrixd computePoseWaypointSceneMatrix(const Pose6d& poseMm, const QString& armId) const;

    osg::Group* sharedWaypointAxes();

    void registerModelNode(const QString& id, osg::MatrixTransform* wrapper);

    void unregisterModelNode(const QString& id);

    osg::MatrixTransform* modelNodeById(const QString& id);

    osg::MatrixTransform* findArmWrapperTransform(const QString& armId) const;

    void ensureEeTrajectoryDrawable();

    void appendEeTrajectorySample(const std::shared_ptr<RobotArmDevice>& arm);

    void updateCadFeaturePickTargetMatrix(const QString& modelId);



    osg::ref_ptr<osgViewer::Viewer> viewer_;

    osg::ref_ptr<osg::Group> root_;

    osg::ref_ptr<osg::Group> worldRoot_;

    osg::ref_ptr<osg::Group> axesRoot_;

    osg::ref_ptr<osg::Group> floorRoot_;

    osg::ref_ptr<osg::Group> contentRoot_;

    osg::ref_ptr<osg::Group> pathRoot_;

    osg::ref_ptr<osg::Group> overlayRoot_;

    osg::ref_ptr<osg::Group> compassOverlayRoot_;

    osg::ref_ptr<osg::Group> cadPickOverlayRoot_;

    osg::ref_ptr<osg::Group> eeTrajectoryRoot_;

    osg::ref_ptr<osg::Geode> eeTrajectoryGeode_;

    osg::ref_ptr<osg::Geometry> eeTrajectoryGeometry_;

    osg::ref_ptr<osg::Group> polishingPathRoot_;

    bool eeTrajectoryRecording_ = false;

    bool eeTrajectoryHasLast_ = false;

    osg::Vec3d eeTrajectoryLastPoint_;

    RobotWorldFloorGridParams worldFloorGridParams_;

    osg::ref_ptr<osg::LightSource> sceneLightSource_;

    RobotOsgModelSelectionManager selectionManager_;

    RobotOsgModelRenderManager modelRenderManager_;

    bool viewerReady_ = false;

    bool active_ = false;

    QString scenePath_;

    bool rightButtonDown_ = false;

    bool middleButtonDown_ = false;

    bool leftButtonDown_ = false;

    QPoint lastDragPos_;

    QPoint lastRotatePos_;

    QPoint lastPanPos_;

    class ROBOTMODELVIEWER_API RobotDataManager* dataManager_ = nullptr;

    RobotOcctWorkspace* occtWorkspace_ = nullptr;

    RobotDeviceRegistry* deviceRegistry_ = nullptr;

    bool cadFeaturePickActive_ = false;

    bool cadFeaturePickContinuous_ = false;

    QString cadFeaturePickModelId_;

    RobotOsgCadFeaturePickController* cadFeaturePickController_ = nullptr;

    QHash<QString, RobotOsgArticulatedArmHandles> articulatedArms_;

    QHash<QString, QString> waypointArmIds_;

    QHash<QString, osg::MatrixTransform*> modelNodesById_;

    QHash<QString, osg::MatrixTransform*> waypointScaleNodes_;

    QHash<QString, float> waypointAppliedScales_;

    osg::ref_ptr<osg::Group> sharedWaypointAxes_;

    int displayBatchDepth_ = 0;

    bool batchSceneChanged_ = false;

    bool batchLightingDirty_ = false;

    bool waypointScaleDirty_ = true;

    bool waypointScaleViewValid_ = false;

    osg::Matrixd waypointScaleViewMatrix_;

    RobotOsgEeDragController eeDragController_;

    RobotOsgEeDragController::ActiveToolFrameLookup activeToolFrameLookup_;

    bool waypointDragActive_ = false;

    QString waypointDragId_;

    QString waypointDragArmId_;

    Pose6d waypointDragStartPose_;

    bool jointDragActive_ = false;

    QString jointDragArmId_;

    std::vector<double> jointDragStartJoints_;

    bool viewDragActive_ = false;

    RobotViewportState viewDragStartState_;

};



#endif // _ROBOTVIEW_OSG_GL_CANVAS_H_

