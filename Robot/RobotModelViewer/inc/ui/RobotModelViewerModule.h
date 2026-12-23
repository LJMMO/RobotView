#ifndef _ROBOTMODELVIEWER_MODULE_H_
#define _ROBOTMODELVIEWER_MODULE_H_
#include "RobotExport.h"

#include "core/RobotTransform3d.h"
#include "core/RobotTypes.h"
#include "model/RobotSceneModel.h"
#include "model/RobotWorldFloorGrid.h"
#include "simulation/RobotMotionInstruction.h"
#include "simulation/RobotArmFrameSet.h"
#include "comm/RobotCommTypes.h"
#include "msg/RobotPropertyPayload.h"
#include "msg/RobotPropertySelection.h"
#include "msg/RobotUndoManager.h"
#include "ui/RobotWorkspaceModule.h"
#include "ui/properties/RobotSharedPropertyPayloadTypes.h"
#include "ui/osg/RobotViewportState.h"
#include "workspace/RobotOcctWorkspace.h"

#include <QHash>
#include <QString>
#include <QWidget>
#include <QMap>
#include <QStringList>
#include <functional>
#include <memory>

class QButtonGroup;
class QJsonObject;
class QLabel;
class QPushButton;
class QSplitter;
class QVBoxLayout;
class ROBOTMODELVIEWER_API RobotOsgViewerWidget;
class ROBOTMODELVIEWER_API RobotOsgModelPropertiesPanel;
class ROBOTMODELVIEWER_API RobotDataManagerWidget;
class ROBOTMODELVIEWER_API RobotDataManager;
class ROBOTMODELVIEWER_API RobotFeatureSurfaceFitPanel;
class ROBOTPCL_API RobotPointCloudModel;
class QShortcut;
class RobotImportProgressDialog;
struct ROBOTMODELVIEWER_API RobotOsgModelInfo;
struct ROBOTMODELVIEWER_API RobotViewportState;

// 三维预览功能模块：提供 OSG 三维中心页面，以及「属性」「数据管理器」停靠面板。
class ROBOTMODELVIEWER_API RobotModelViewerModule : public QWidget, public RobotWorkspaceModule
{
    Q_OBJECT

public:
    enum class ViewportDisplayMode
    {
        Osg = 0,
        Image,
        Both
    };

    explicit RobotModelViewerModule(QWidget* parent = nullptr);
    ~RobotModelViewerModule() override;

    // RobotWorkspaceModule
    QString moduleId() const override;
    QString title() const override;
    QWidget* centralWidget() override;
    QList<DockSpec> docks() const override;
    void setDataManager(RobotDataManager* manager) override;
    void setMessageBus(RobotMessageBus* bus) override;
    void activate() override;
    void deactivate() override;
    void applyThemeToModule() override;
    void applyAppSettingsToModule() override;
    bool saveToProject(RobotJunProjectWriter& writer, QString& errorMessage) override;
    bool loadFromProject(RobotJunProjectReader& reader, QString& errorMessage) override;
    void resetProjectData() override;

    // 将标定/YOLO 图像预览嵌套进三维视口中心（与 OSG 共用同一区域）。
    void setEmbeddedImagePreview(QWidget* imagePreviewWidget);
    ViewportDisplayMode viewportDisplayMode() const;
    void setViewportDisplayMode(ViewportDisplayMode mode);
    void setImagePreviewAvailable(bool available);
    void displayPointCloudModel(const std::shared_ptr<RobotPointCloudModel>& model);
    void displayPointCloudById(const QString& modelId);
    void displayArmDevice(const std::shared_ptr<class ROBOTMODELVIEWER_API RobotArmDevice>& arm);
    void updateArmDevice(const std::shared_ptr<class ROBOTMODELVIEWER_API RobotArmDevice>& arm);
    void removeArmDevice(const QString& deviceId);
    void setProgramTrajectoryRecording(bool enabled);
    void clearProgramTrajectory();
    void displayPoseWaypoint(
        const QString& id,
        const QString& name,
        const Pose6d& poseMm,
        const QString& armId = QString());
    void displayPoseWaypoints(const std::vector<RobotPoseWaypointData>& waypoints);
    void removePoseWaypoints(const std::vector<QString>& ids);
    void removePoseWaypoint(const QString& id);
    void clearPointCloudModels();
    void showPropertySelection(const RobotPropertyPayload& payload);
    void updatePropertySelection(const RobotPropertyPayload& payload);
    void selectPoseWaypoint(const QString& id);
    void setActiveFrameSetProvider(std::function<RobotArmFrameSet()> provider);
    void updateArmSimulationPose(
        const std::shared_ptr<class ROBOTMODELVIEWER_API RobotArmDevice>& arm,
        const RobotArmFrameSet& frameSet);
    void syncArmFrameAxes(
        const QString& armId,
        const std::shared_ptr<class ROBOTMODELVIEWER_API RobotArmDevice>& arm,
        const RobotArmFrameSet& frameSet);
    void clearArmFrameAxes(const QString& armId);
    void refreshFeatureSurfaceCloudList();
    void setPolishingPathPreview(
        const std::vector<Pose6d>& posesMm,
        bool showAxisX = true,
        bool showAxisY = true,
        bool showAxisZ = true,
        bool showPathLines = true);
    void clearPolishingPathPreview();
    void setCadFeaturePickMode(int pickKind, const QString& modelId = QString(), bool continuous = false);
    void onInstructionSelectionCleared();
    void applyWorldFloorGridParams(const RobotWorldFloorGridParams& params);

    RobotDataManagerWidget* dataManagerWidget() const { return dataManagerWidget_; }
    RobotOcctWorkspace& occtWorkspace() { return occtWorkspace_; }
    const RobotOcctWorkspace& occtWorkspace() const { return occtWorkspace_; }
    void syncSceneModelsToBackend();
    QHash<QString, RobotTransform3d> modelShapeToWorldSceneMm() const;
    void setDeviceRegistry(class ROBOTKINEMATICS_API RobotDeviceRegistry* registry);
    void setUndoManager(RobotUndoManager* manager);
    void setActiveArmIdProvider(std::function<QString()> provider);
    RobotPropertyPayload propertyCommitBaseline(const QString& pageId) const;

signals:
    void poseWaypointTransformed(const QString& id, const Pose6d& poseMm, const QString& armId);
    void poseWaypointSelected(const QString& id);
    void propertyCommitted(const RobotPropertyPayload& payload);
    void propertyPreviewChanged(const RobotPropertyPayload& payload);
    void armJointsEdited(const std::shared_ptr<class ROBOTMODELVIEWER_API RobotArmDevice>& arm);
    void programPlayRequested();
    void programPauseRequested();
    void programStopRequested();
    void programPlaybackSpeedChanged(double speed);
    void cadFeatureEdgePicked(const QString& modelId, int edgeIndex);
    void cadFeatureFacePicked(const QString& modelId, int faceIndex);
    void viewportSelectionCleared();

public slots:
    void showOsgViewport();
    void showImageViewport();
    void showBothViewports();
    void importPointCloud();
    void importCadModel();
    void exportPointCloud();
    void exportPointCloudById(const QString& objectId);

private slots:
    void refreshSceneObjects();
    void onSceneObjectActivated(const QString& objectId);
    void onSceneObjectDeleteRequested(const QString& objectId);
    void onClearSceneRequested();
    void onViewportModelSelected(const RobotOsgModelInfo& info);
    void onViewportModelSelectionCleared();
    void onPropertyPayloadCommitted(const RobotPropertyPayload& payload);
    void onUndoMutationApplied(const QString& topic, const RobotPropertyPayload& payload);
    void recordPoseWaypointTransformUndo(
        const QString& id,
        const Pose6d& beforePose,
        const Pose6d& afterPose,
        const QString& armId);
    void recordArmJointsUndo(
        const QString& armId,
        const std::vector<double>& beforeJoints,
        const std::vector<double>& afterJoints);
    void recordViewportUndo(
        const RobotViewportState& before,
        const RobotViewportState& after,
        RobotViewportUndoMerge merge = RobotViewportUndoMerge::Discrete);
    void onFeatureSurfaceSelectionChanged(const QString& cloudModelId);
    void onFeatureSurfaceExtractRequested(const QString& featureCloudId, double distanceMm);
    void onFeatureSurfaceFitRequested(const QString& featureCloudId, double distanceMm);
    void onFeatureSurfaceFitClearRequested();
    void onSceneObjectVisibilityRequested(const QString& objectId, bool visible);
    void removeSceneObjectTree(const QString& objectId);
    void finishImportProgress();

protected:
    bool eventFilter(QObject* watched, QEvent* event) override;

private:
    /// 订阅属性选中并把属性页提交发布回总线；属性宿主由本模块持有，故订阅落在这里。
    void bindMessageBus();
    void bindDeviceMessageBus();
    void bindUndoManager();
    void syncViewportUndoRedoToolbar();
    void setupViewportModeBar(QVBoxLayout* pageLayout);
    void applyViewportDisplayMode();
    void applyViewportPageTheme();
    void updateViewportModeButtons();
    void updateStatus(const QString& message);
    bool showPointCloudModel(const std::shared_ptr<RobotPointCloudModel>& model, QString* errorMessage = nullptr);
    bool restoreProjectPointCloud(
        RobotJunProjectReader& reader,
        const QJsonObject& entry,
        QString& errorMessage);
    bool restoreProjectCadModel(
        RobotJunProjectReader& reader,
        const QJsonObject& entry,
        QString& errorMessage);
    Pose6d activeTcpPoseInBase(const std::shared_ptr<class ROBOTMODELVIEWER_API RobotArmDevice>& arm) const;
    void refreshArmFrameOverlays(const std::shared_ptr<class ROBOTMODELVIEWER_API RobotArmDevice>& arm);

    RobotDataManager* dataManager_ = nullptr;
    QWidget* viewportCentralPage_ = nullptr;
    QSplitter* viewportSplitter_ = nullptr;
    QWidget* viewportModeBar_ = nullptr;
    QLabel* viewportModeLabel_ = nullptr;
    QPushButton* showOsgButton_ = nullptr;
    QPushButton* showImageButton_ = nullptr;
    QPushButton* showBothButton_ = nullptr;
    QButtonGroup* viewportModeGroup_ = nullptr;
    RobotOsgViewerWidget* osgViewer_ = nullptr;
    QWidget* embeddedImagePreview_ = nullptr;
    bool viewportActive_ = false;
    bool imagePreviewAvailable_ = false;
    ViewportDisplayMode displayMode_ = ViewportDisplayMode::Osg;
    RobotOsgModelPropertiesPanel* modelPropertiesPanel_ = nullptr;
    RobotDataManagerWidget* dataManagerWidget_ = nullptr;
    RobotFeatureSurfaceFitPanel* featureSurfaceFitPanel_ = nullptr;
    QShortcut* escClearSelectionShortcut_ = nullptr;
    RobotOcctWorkspace occtWorkspace_;
    QMap<QString, QStringList> armFrameAxisIds_;
    std::function<RobotArmFrameSet()> activeFrameSetProvider_;
    // Tier 2 载荷只带 armId，按 ID 解析设备对象靠这份注册表。
    class ROBOTKINEMATICS_API RobotDeviceRegistry* deviceRegistry_ = nullptr;
    RobotUndoManager* undoManager_ = nullptr;
    std::function<QString()> activeArmIdProvider_;
    bool messageBusBound_ = false;
    bool undoManagerBound_ = false;
    bool importInProgress_ = false;
    bool featureSurfaceBusy_ = false;
    RobotImportProgressDialog* importProgress_ = nullptr;
};

#endif // _ROBOTMODELVIEWER_MODULE_H_
