#ifndef _ROBOTDEVICELIBRARY_MODULE_H_
#define _ROBOTDEVICELIBRARY_MODULE_H_
#include "RobotExport.h"

#include "core/RobotTypes.h"
#include "simulation/RobotArmFrameSet.h"
#include "simulation/RobotArmProgramSet.h"
#include "simulation/RobotMotionInstruction.h"
#include "ui/RobotDeviceProgramData.h"
#include "ui/RobotWorkspaceModule.h"
#include "device/RobotDeviceRegistry.h"
#include "comm/RobotCommTypes.h"
#include "msg/RobotUndoManager.h"

#include "ui/properties/RobotSharedPropertyPayloadTypes.h"

#include <QHash>
#include <QWidget>
#include <memory>
#include <vector>

class QJsonObject;
class RobotCommGatewayClient;
class RobotSignalBindingEngine;
class RobotSignalPanelWidget;
class RobotSignalCanvasDialog;

class ROBOTDEVICELIBRARY_API RobotArmParamsPanel;
class ROBOTDEVICELIBRARY_API RobotArmDevice;
class ROBOTDEVICELIBRARY_API RobotDataManager;
class ROBOTDEVICELIBRARY_API RobotDeviceTreePanel;
class RobotProgramService;
class RobotFrameService;
class RobotCommService;
class RobotSimulationService;
class RobotApplicationState;

class ROBOTDEVICELIBRARY_API RobotDeviceLibraryModule : public QWidget, public RobotWorkspaceModule
{
    Q_OBJECT

public:
    explicit RobotDeviceLibraryModule(QWidget* parent = nullptr);

    QString moduleId() const override;
    QString title() const override;
    QWidget* centralWidget() override;
    QList<DockSpec> docks() const override;
    void setDataManager(RobotDataManager* manager) override;
    void setMessageBus(RobotMessageBus* bus) override;
    void activate() override;
    void applyThemeToModule() override;
    bool saveToProject(RobotJunProjectWriter& writer, QString& errorMessage) override;
    bool loadFromProject(RobotJunProjectReader& reader, QString& errorMessage) override;
    void resetProjectData() override;

    RobotSignalBindingEngine* bindingEngine() const { return bindingEngine_; }

    std::shared_ptr<RobotArmDevice> activeArm() const { return activeArm_; }
    RobotArmProgramSet activeProgramSet() const;
    RobotArmFrameSet activeFrameSet() const;
    RobotDeviceRegistry& deviceRegistry();
    const RobotDeviceRegistry& deviceRegistry() const;
    void setApplicationState(RobotApplicationState* state) { applicationState_ = state; }
    RobotApplicationState* applicationState() const { return applicationState_; }
    void setJunExtractPrefix(const QString& prefix) { junExtractPrefix_ = prefix; }
    void setUndoManager(RobotUndoManager* manager);
    void configureSimulationService(RobotSimulationService* simulationService);
    void cleanupJunExtractDir() const;
    /// 向当前活动臂程序批量追加 LIN + 场景轨迹点。成功返回条数，失败返回 -1。
    int appendLinearPoses(const std::vector<Pose6d>& posesMm, QString* errorMessage = nullptr);
    int appendPolishingTrajectory(
        const std::vector<Pose6d>& approachMm,
        const std::vector<Pose6d>& machiningMm,
        const std::vector<Pose6d>& retractMm,
        QString* errorMessage = nullptr);

    void armCatalog(QStringList* armIds, QStringList* armNames) const;

signals:
    void armDeviceReady(const std::shared_ptr<RobotArmDevice>& arm);
    void armDeviceUpdated(const std::shared_ptr<RobotArmDevice>& arm);
    void armSimulationPoseUpdated(const std::shared_ptr<RobotArmDevice>& arm);
    void armDeviceRemoved(const QString& deviceId);
    void poseWaypointAdded(
        const QString& id,
        const QString& name,
        const Pose6d& poseMm,
        const QString& armId);
    void poseWaypointRemoved(const QString& id);
    void poseWaypointBatchAdded(const RobotPoseWaypointBatch& batch);
    void poseWaypointActivateRequested(const QString& id);
    void armFrameSetChanged(const QString& deviceId, const RobotArmFrameSet& frameSet);
    void instructionSelectionCleared();
    void programTrajectoryRecordingChanged(bool enabled);
    void programTrajectoryCleared();
    void exportProgramRequested();
    void activeArmPresenceChanged(bool hasActiveArm);
    void commSessionActivateRequested(const RobotCommSession& session);
    void physicalEndpointActivateRequested(
        const RobotPhysicalEndpoint& endpoint,
        const QStringList& sessionNames,
        const QStringList& sessionIds);
    void signalBindingActivateRequested(
        const RobotSignalBinding& binding,
        const QStringList& virtualNames,
        const QStringList& virtualIds,
        const QStringList& endpointNames,
        const QStringList& endpointIds);
    void virtualSignalActivateRequested(const RobotVirtualSignal& signal);
    void commSessionEdited(const RobotCommSession& session);
    void physicalEndpointEdited(const RobotPhysicalEndpoint& endpoint);
    void signalBindingEdited(const RobotSignalBinding& binding);

public slots:
    void clearInstructionSelection();
    void onDataManagerDeviceActivated(const QString& objectId);
    void onDataManagerDeviceDeleteRequested(const QString& objectId);
    void onPoseWaypointTransformed(
        const QString& id,
        const Pose6d& poseMm,
        const QString& armId);
    void onPoseWaypointSelected(const QString& id);
    void onLogicInstructionEdited(int index, const RobotMotionInstruction& instruction);
    void onCallInstructionEdited(int index, const RobotMotionInstruction& instruction);
    void onFrameInstructionEdited(int index, const RobotMotionInstruction& instruction);
    void onArmFrameEdited(const RobotArmFrameEntry& entry);
    void onArmJointsEdited(const std::shared_ptr<RobotArmDevice>& arm);
    void onProgramPlayRequested();
    void onProgramPauseRequested();
    void onProgramStopRequested();
    void onProgramPlaybackSpeedChanged(double speed);
    void onCommSessionEdited(const RobotCommSession& session);
    void onPhysicalEndpointEdited(const RobotPhysicalEndpoint& endpoint);
    void onSignalBindingEdited(const RobotSignalBinding& binding);
    void onVirtualSignalEdited(const RobotVirtualSignal& signal);

private slots:
    void onImportUrdfRequested();
    void onCatalogImportRequested(const QString& urdfPath);
    void onDeviceRemoveRequested(const QString& deviceId);
    void onArmParamsChanged();
    void onArmProgramChanged(const RobotArmProgramSet& programSet);
    void onArmFrameSetChanged(const RobotArmFrameSet& frameSet);
    void onPlayFromDataManagerRequested();

private:
    void importUrdfFileWithProgress(const QString& urdfPath);
    void registerArmDevice(const std::shared_ptr<RobotArmDevice>& arm);
    void selectArm(const std::shared_ptr<RobotArmDevice>& arm);
    void upsertDeviceObject(const std::shared_ptr<RobotArmDevice>& arm);
    void syncActiveArmProgram(const RobotArmProgramSet& programSet);
    void syncActiveArmFrameSet(const RobotArmFrameSet& frameSet);
    void syncActiveArmProgramData(
        const RobotArmProgramSet& programSet,
        const RobotArmFrameSet& frameSet);
    void playActiveArmProgramFromDataManager();
    bool restoreProjectArm(
        RobotJunProjectReader& reader,
        const QJsonObject& entry,
        QString& errorMessage);
    void emitProgramWaypoints(const QString& armId, const RobotRobotProgram& program);
    void emitActiveProgramWaypoints(const QString& armId);
    QString junExtractRoot() const;
    /// 把自身的 *ActivateRequested 信号接到总线发布，并订阅对应的属性提交回写。
    void bindMessageBus();
    /// 设备与程序事件的总线接线，载荷一律为 ID 引用而非 shared_ptr。
    void bindDeviceMessageBus();
    void bindUndoBusHandlers();
    RobotArmMutationSnapshot buildArmMutationSnapshot(const std::shared_ptr<RobotArmDevice>& arm) const;
    bool restoreArmFromMutationSnapshot(
        const RobotArmMutationSnapshot& snapshot,
        const QString& sourceModuleId);
    void removeArmDeviceLocal(const QString& deviceId);
    RobotPoseWaypointData waypointDataForId(const QString& id) const;
    void publishArmDeviceStateMessage(
        const std::shared_ptr<RobotArmDevice>& arm,
        const QLatin1String& action,
        const QString& sourceModuleId);
    RobotArmDeviceRef armRef(const std::shared_ptr<RobotArmDevice>& arm, bool bump);
    void scanVirtualSignalsFromPrograms();
    void syncCommDataManager();
    void upsertCommSession(const RobotCommSession& session);
    void upsertCommEndpoint(const RobotPhysicalEndpoint& endpoint);
    void upsertCommBinding(const RobotSignalBinding& binding);
    void upsertVirtualSignal(const RobotVirtualSignal& signal);
    void refreshCommUiFromState();
    void openSignalCanvas();

    QWidget* centralPlaceholder_ = nullptr;
    RobotDeviceTreePanel* deviceTreePanel_ = nullptr;
    RobotArmParamsPanel* armParamsPanel_ = nullptr;
    RobotSignalPanelWidget* signalPanel_ = nullptr;
    RobotSignalCanvasDialog* canvasDialog_ = nullptr;
    RobotCommGatewayClient* commGatewayClient_ = nullptr;
    RobotSignalBindingEngine* bindingEngine_ = nullptr;
    RobotDataManager* dataManager_ = nullptr;
    std::shared_ptr<RobotArmDevice> activeArm_;
    RobotApplicationState* applicationState_ = nullptr;
    QString junExtractPrefix_;
    RobotUndoManager* undoManager_ = nullptr;
    bool messageBusBound_ = false;
    bool armImportInProgress_ = false;
};

#endif // _ROBOTDEVICELIBRARY_MODULE_H_
