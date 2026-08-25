#ifndef _ROBOTMODELVIEWER_MODULE_H_
#define _ROBOTMODELVIEWER_MODULE_H_
#include "RobotExport.h"

#include "core/RobotTypes.h"
#include "model/RobotSceneModel.h"
#include "planning/RobotPointCloudNormalEstimator.h"
#include "planning/RobotFeatureRelativeHeightEstimator.h"
#include "simulation/RobotMotionInstruction.h"
#include "simulation/RobotArmFrameSet.h"
#include "ui/RobotWorkspaceModule.h"
#include "workspace/RobotOcctWorkspace.h"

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
class ROBOTMODELVIEWER_API RobotTrajectoryPlanningPanel;
class ROBOTPCL_API RobotPointCloudModel;
class QShortcut;
struct ROBOTMODELVIEWER_API RobotOsgModelInfo;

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

    // RobotWorkspaceModule
    QString moduleId() const override;
    QString title() const override;
    QWidget* centralWidget() override;
    QList<DockSpec> docks() const override;
    void setDataManager(RobotDataManager* manager) override;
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
    void displayArmDevice(const std::shared_ptr<class ROBOTMODELVIEWER_API RobotArmDevice>& arm);
    void updateArmDevice(const std::shared_ptr<class ROBOTMODELVIEWER_API RobotArmDevice>& arm);
    void removeArmDevice(const QString& deviceId);
    void setProgramTrajectoryRecording(bool enabled);
    void clearProgramTrajectory();
    void displayPoseWaypoint(
        const QString& id,
        const QString& name,
        const Pose6d& poseMeters,
        const QString& armId = QString());
    void removePoseWaypoint(const QString& id);
    void clearPointCloudModels();
    void selectPoseWaypoint(const QString& id);
    void showLogicInstructionProperties(int index, const RobotMotionInstruction& instruction);
    void showCallInstructionProperties(
        int index,
        const RobotMotionInstruction& instruction,
        const QStringList& programIds,
        const QStringList& programNames);
    void showFrameInstructionProperties(
        int index,
        const RobotMotionInstruction& instruction,
        const RobotArmFrameSet& frameSet);
    void showArmFrameProperties(const RobotArmFrameEntry& entry);
    void showArmBasicProperties(const std::shared_ptr<class ROBOTMODELVIEWER_API RobotArmDevice>& arm);
    void refreshArmBasicProperties(const std::shared_ptr<class ROBOTMODELVIEWER_API RobotArmDevice>& arm);
    void updateArmBasicEndEffector(const Pose6d& poseMeters);
    void setActiveFrameSetProvider(std::function<RobotArmFrameSet()> provider);
    void updateArmSimulationPose(
        const std::shared_ptr<class ROBOTMODELVIEWER_API RobotArmDevice>& arm,
        const RobotArmFrameSet& frameSet);
    void syncArmFrameAxes(
        const QString& armId,
        const std::shared_ptr<class ROBOTMODELVIEWER_API RobotArmDevice>& arm,
        const RobotArmFrameSet& frameSet);
    void clearArmFrameAxes(const QString& armId);
    void refreshTrajectoryPlanningCloudList();
    void setPolishingPathPreview(const std::vector<Pose6d>& posesMeters);
    void clearPolishingPathPreview();
    void setCadFeaturePickMode(int pickKind, const QString& modelId = QString(), bool continuous = false);
    void onInstructionSelectionCleared();

    RobotDataManagerWidget* dataManagerWidget() const { return dataManagerWidget_; }
    RobotOcctWorkspace& occtWorkspace() { return occtWorkspace_; }
    const RobotOcctWorkspace& occtWorkspace() const { return occtWorkspace_; }
    void syncSceneModelsToBackend();
    void setDeviceRegistry(class ROBOTKINEMATICS_API RobotDeviceRegistry* registry);

signals:
    void poseWaypointTransformed(const QString& id, const Pose6d& poseMeters, const QString& armId);
    void poseWaypointSelected(const QString& id);
    void logicInstructionEdited(int index, const RobotMotionInstruction& instruction);
    void callInstructionEdited(int index, const RobotMotionInstruction& instruction);
    void frameInstructionEdited(int index, const RobotMotionInstruction& instruction);
    void armFrameEdited(const RobotArmFrameEntry& entry);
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

private slots:
    void refreshSceneObjects();
    void onSceneObjectActivated(const QString& objectId);
    void onSceneObjectDeleteRequested(const QString& objectId);
    void onClearSceneRequested();
    void onViewportModelSelected(const RobotOsgModelInfo& info);
    void onViewportModelSelectionCleared();
    void onComputeNormalsRequested(
        const QString& cloudModelId,
        int blockIndex,
        const RobotPointCloudNormalEstimateParams& params);
    void onComputeFeatureHeightRequested(
        const QString& cloudModelId,
        int blockIndex,
        const RobotFeatureRelativeHeightParams& params);
    void onExportFeatureCloudRequested(const QString& cloudModelId, int blockIndex);
    void onFeatureSightLinesRequested(
        const QString& cloudModelId,
        int blockIndex,
        bool enabled);

protected:
    bool eventFilter(QObject* watched, QEvent* event) override;

private:
    void setupViewportModeBar(QVBoxLayout* pageLayout);
    void applyViewportDisplayMode();
    void applyViewportPageTheme();
    void updateViewportModeButtons();
    void updateStatus(const QString& message);
    bool showPointCloudModel(const std::shared_ptr<RobotPointCloudModel>& model, QString* errorMessage = nullptr);
    bool refreshDisplayedPointCloud(
        const std::shared_ptr<RobotPointCloudModel>& model,
        int blockIndex,
        QString* errorMessage = nullptr);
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
    RobotTrajectoryPlanningPanel* trajectoryPlanningPanel_ = nullptr;
    QShortcut* escClearSelectionShortcut_ = nullptr;
    RobotOcctWorkspace occtWorkspace_;
    QMap<QString, QStringList> armFrameAxisIds_;
    std::function<RobotArmFrameSet()> activeFrameSetProvider_;
};

#endif // _ROBOTMODELVIEWER_MODULE_H_
