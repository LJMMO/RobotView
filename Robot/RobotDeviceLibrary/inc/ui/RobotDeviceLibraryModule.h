#ifndef _ROBOTDEVICELIBRARY_MODULE_H_
#define _ROBOTDEVICELIBRARY_MODULE_H_
#include "RobotExport.h"

#include "core/RobotTypes.h"
#include "simulation/RobotArmFrameSet.h"
#include "simulation/RobotArmProgramSet.h"
#include "simulation/RobotMotionInstruction.h"
#include "ui/RobotWorkspaceModule.h"
#include "device/RobotDeviceRegistry.h"

#include <QWidget>
#include <memory>
#include <vector>

class QJsonObject;

class ROBOTDEVICELIBRARY_API RobotArmParamsPanel;
class ROBOTDEVICELIBRARY_API RobotArmDevice;
class ROBOTDEVICELIBRARY_API RobotDataManager;
class ROBOTDEVICELIBRARY_API RobotDeviceTreePanel;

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
    void activate() override;
    void applyThemeToModule() override;
    bool saveToProject(RobotJunProjectWriter& writer, QString& errorMessage) override;
    bool loadFromProject(RobotJunProjectReader& reader, QString& errorMessage) override;
    void resetProjectData() override;

    std::shared_ptr<RobotArmDevice> activeArm() const { return activeArm_; }
    RobotArmProgramSet activeProgramSet() const;
    RobotArmFrameSet activeFrameSet() const;
    RobotDeviceRegistry& deviceRegistry() { return deviceRegistry_; }
    const RobotDeviceRegistry& deviceRegistry() const { return deviceRegistry_; }
    void setJunExtractPrefix(const QString& prefix) { junExtractPrefix_ = prefix; }
    void cleanupJunExtractDir() const;
    /// 向当前活动臂程序批量追加 LIN + 场景轨迹点。成功返回条数，失败返回 -1。
    int appendLinearPoses(const std::vector<Pose6d>& posesMeters, QString* errorMessage = nullptr);
    int appendPolishingTrajectory(
        const std::vector<Pose6d>& approachMeters,
        const std::vector<Pose6d>& machiningMeters,
        const std::vector<Pose6d>& retractMeters,
        QString* errorMessage = nullptr);

signals:
    void armDeviceReady(const std::shared_ptr<RobotArmDevice>& arm);
    void armDeviceUpdated(const std::shared_ptr<RobotArmDevice>& arm);
    void armSimulationPoseUpdated(const std::shared_ptr<RobotArmDevice>& arm);
    void armDeviceRemoved(const QString& deviceId);
    void poseWaypointAdded(
        const QString& id,
        const QString& name,
        const Pose6d& poseMeters,
        const QString& armId);
    void poseWaypointRemoved(const QString& id);
    void poseWaypointActivateRequested(const QString& id);
    void logicInstructionActivateRequested(int index, const RobotMotionInstruction& instruction);
    void callInstructionActivateRequested(
        int index,
        const RobotMotionInstruction& instruction,
        const QStringList& programIds,
        const QStringList& programNames);
    void frameInstructionActivateRequested(
        int index,
        const RobotMotionInstruction& instruction,
        const RobotArmFrameSet& frameSet);
    void armFrameActivateRequested(const RobotArmFrameEntry& entry);
    void armFrameSetChanged(const QString& deviceId, const RobotArmFrameSet& frameSet);
    void instructionSelectionCleared();
    void programTrajectoryRecordingChanged(bool enabled);
    void programTrajectoryCleared();
    void exportProgramRequested();
    void activeArmPresenceChanged(bool hasActiveArm);

public slots:
    void clearInstructionSelection();
    void onDataManagerDeviceActivated(const QString& objectId);
    void onDataManagerDeviceDeleteRequested(const QString& objectId);
    void onPoseWaypointTransformed(
        const QString& id,
        const Pose6d& poseMeters,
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

    QWidget* centralPlaceholder_ = nullptr;
    RobotDeviceTreePanel* deviceTreePanel_ = nullptr;
    RobotArmParamsPanel* armParamsPanel_ = nullptr;
    RobotDataManager* dataManager_ = nullptr;
    std::shared_ptr<RobotArmDevice> activeArm_;
    RobotDeviceRegistry deviceRegistry_;
    QString junExtractPrefix_;
};

#endif // _ROBOTDEVICELIBRARY_MODULE_H_
