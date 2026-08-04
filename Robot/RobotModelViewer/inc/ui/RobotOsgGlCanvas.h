#ifndef _ROBOTVIEW_OSG_GL_CANVAS_H_
#define _ROBOTVIEW_OSG_GL_CANVAS_H_
#include "RobotExport.h"

#include "core/RobotColoredPointCloud.h"
#include "core/RobotTypes.h"
#include "model/RobotWorldFloorGrid.h"
#include "ui/osg/RobotOsgArticulatedArmBuilder.h"
#include "ui/osg/RobotOsgEeDragController.h"
#include "ui/osg/RobotOsgFillDirectionMode.h"
#include "ui/osg/RobotOsgModelRenderManager.h"
#include "ui/osg/RobotOsgModelSelectionManager.h"
#include "ui/osg/RobotOsgModelEditController.h"
#include "ui/osg/RobotOsgSolidModelingController.h"
#include "ui/osg/RobotOsgVisualHoleManager.h"

#include <QColor>
#include <QHash>
#include <QList>
#include <QString>
#include <QOpenGLWidget>
#include <QPoint>

#include <QPointF>

#include <memory>
#include <vector>
#include <osg/Group>
#include <osg/LightSource>
#include <osg/ref_ptr>
#include <osg/Vec3d>

namespace osg
{
class Geode;
class Geometry;
}

namespace osg
{
class Node;
}

namespace osgViewer
{
class Viewer;
}

class ROBOTMODELVIEWER_API RobotArmDevice;
class RobotOcctWorkspace;
class ROBOTKINEMATICS_API RobotDeviceRegistry;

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
    bool displayModel(osg::Node* node, const RobotOsgModelLoadOptions& options);
    bool displayColoredPointCloud(
        const RobotColoredPointCloud& cloud,
        const RobotOsgModelLoadOptions& options);
    bool displayArticulatedArm(const std::shared_ptr<RobotArmDevice>& arm);
    void updateArticulatedArm(const std::shared_ptr<RobotArmDevice>& arm);
    bool removeArticulatedArm(const QString& armId);
    void setEeTrajectoryRecording(bool enabled);
    void clearEeTrajectory();
    /// 打磨路径预览：poses 为米制，与点云同一坐标系（通常为相机系）。
    void setPolishingPathPreview(const std::vector<Pose6d>& posesMeters);
    void clearPolishingPathPreview();
    // poseMeters：机械臂基座系末端位姿（m + °）；若提供 armId 则叠到该臂场景位姿上。
    bool displayPoseWaypoint(
        const QString& id,
        const QString& name,
        const Pose6d& poseMeters,
        const QString& armId = QString());
    void setActive(bool active);
    bool hasScene() const;
    QString scenePath() const;

    void setStandardView(StandardView view);
    void zoomView(double factor);
    void frameContent();
    void setViewerBackgroundColor(const QColor& color);
    void setSceneLightingEnabled(bool enabled);
    void setWorldFloorGridParams(const RobotWorldFloorGridParams& params);
    RobotWorldFloorGridParams worldFloorGridParams() const { return worldFloorGridParams_; }
    QList<RobotOsgModelInfo> sceneModels() const;
    QString selectedModelId() const;
    bool selectModelById(const QString& modelId);
    bool removeModelById(const QString& modelId);
    void clearScene();
    void clearSelection();
    void applyModelColor(const QString& modelId, const QColor& color);
    void applyModelTexture(const QString& modelId, const QString& imagePath);
    void clearModelRender(const QString& modelId);
    bool replaceModelMesh(const QString& modelId, const RobotOcctMeshData& mesh);
    void setModelOperationModeActive(bool active);
    bool isModelOperationModeActive() const { return modelOperationModeActive_; }
    void setModelOperationConfig(
        const QString& modelId,
        double primarySize,
        double depth,
        RobotOsgModelEditTool toolType,
        RobotOsgFillDirectionMode fillDirectionMode,
        RobotOsgCutInteractionMode interactionMode);
    void clearVisualHoles(const QString& modelId);
    bool rebuildSolidModelingPart(const QString& modelId, const QString& partId, QString& errorMessage);
    bool createBlankPartModel(const QString& partId, QString& outModelId, QString& errorMessage);
    void frameStandardSketchPlane(int planeKindIndex);
    void frameCustomSketchPlane(
        double ox, double oy, double oz,
        double nx, double ny, double nz,
        double xx, double xy, double xz);
    void setSolidModelingModeActive(bool active);
    void setSolidModelingTargetModelId(const QString& modelId);
    void setSolidModelingInteractionMode(int mode);
    void setSolidModelingSketchTool(int tool);
    void syncSolidModelingSketchOverlay(
        const QList<QPair<QPointF, QPointF>>& lines,
        const QList<QPair<QPointF, QPointF>>& rectangles,
        const QList<QPair<QPointF, double>>& circles);
    void getSolidModelingViewportSketch(
        QList<QPair<QPointF, QPointF>>& lines,
        QList<QPair<QPointF, QPointF>>& rectangles,
        QList<QPair<QPointF, double>>& circles) const;
    void updateSolidModelingSketchPlaneFromSelection(const QString& partId, const QString& featureId);
    bool isSolidModelingModeActive() const { return solidModelingModeActive_; }
    bool exportModelStep(const QString& modelId, const QString& filePath, QString& errorMessage);
    bool exportModelStl(const QString& modelId, const QString& filePath, QString& errorMessage);
    void restoreModelImportState(const QString& modelId);
    void setDataManager(class ROBOTMODELVIEWER_API RobotDataManager* manager);
    // 本文档的 OCCT 工作区，由所属模块注入；canvas 会转发给两个控制器。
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
    /// 轨迹点被罗盘/属性面板改位姿后：pose 为机械臂基座系（m + °）。
    void poseWaypointTransformed(const QString& id, const Pose6d& poseMeters, const QString& armId);
    /// 末端执行器拖动 IK 后关节已更新，供设备参数面板刷新。
    void armJointsEdited(const std::shared_ptr<RobotArmDevice>& arm);
    void sceneModelsChanged();
    void modelOperationStatus(const QString& message);
    void modelOperationBusyChanged(bool busy);
    void solidModelingStatus(const QString& message);
    void solidModelingFacePlanePicked(double px, double py, double pz, double nx, double ny, double nz);
    void solidModelingThreePointPlanePicked(
        double p1x, double p1y, double p1z,
        double p2x, double p2y, double p2z,
        double p3x, double p3y, double p3z);
    void solidModelingEdgeIndexPicked(int edgeIndex);
    void solidModelingViewportSketchChanged();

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
    void handleOperationHover(int x, int y);
    void handleOperationPress(int x, int y);
    void handleSolidModelingPress(int x, int y);
    void handleOperationMove(int x, int y);
    void handleOperationRelease();
    osg::MatrixTransform* findModelTransform(RobotOsgSceneModelData* modelData) const;
    void syncSelectedModelToBackend();
    void syncPoseWaypointTransformIfNeeded(const RobotOsgModelInfo& info);
    bool tryWaypointPoseInArmBase(
        const QString& waypointId,
        const QString& armId,
        Pose6d& outPoseMeters) const;
    void syncEndEffectorGizmoForSelection(const RobotOsgModelInfo& info);
    osg::MatrixTransform* findArmWrapperTransform(const QString& armId) const;
    void ensureEeTrajectoryDrawable();
    void appendEeTrajectorySample(const std::shared_ptr<RobotArmDevice>& arm);

    osg::ref_ptr<osgViewer::Viewer> viewer_;
    osg::ref_ptr<osg::Group> root_;
    osg::ref_ptr<osg::Group> axesRoot_;
    osg::ref_ptr<osg::Group> floorRoot_;
    osg::ref_ptr<osg::Group> contentRoot_;
    osg::ref_ptr<osg::Group> compassOverlayRoot_;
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
    bool modelOperationModeActive_ = false;
    bool solidModelingModeActive_ = false;
    RobotOsgSolidModelingController* solidModelingController_ = nullptr;
    osg::ref_ptr<osg::Group> sketchOverlayRoot_;
    RobotOsgVisualHoleManager visualHoleManager_;
    RobotOsgModelEditController* modelEditController_ = nullptr;
    QHash<QString, RobotOsgArticulatedArmHandles> articulatedArms_;
    QHash<QString, QString> waypointArmIds_;
    RobotOsgEeDragController eeDragController_;
};

#endif // _ROBOTVIEW_OSG_GL_CANVAS_H_
