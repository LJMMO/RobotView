#include "ui/RobotDeviceLibraryModule.h"

#include "app/RobotAppPaths.h"
#include "core/RobotTypes.h"
#include "data/RobotDataManager.h"
#include "data/RobotDataObject.h"
#include "device/RobotArmDevice.h"
#include "device/RobotDeviceRegistry.h"
#include "io/RobotArmImporter.h"
#include "io/RobotAppLogger.h"
#include "io/RobotJunProject.h"
#include "kinematics/RobotUrdfJoint.h"
#include "simulation/RobotMotionInstructionType.h"
#include "simulation/RobotMotionInstruction.h"
#include "ui/RobotAppTheme.h"
#include "ui/RobotArmParamsPanel.h"
#include "ui/RobotDeviceProgramData.h"
#include "comm/RobotCommGatewayClient.h"
#include "services/RobotProgramService.h"
#include "services/RobotFrameService.h"
#include "services/RobotCommService.h"
#include "services/RobotSimulationService.h"
#include "RobotApplicationState.h"
#include "simulation/RobotRobotProgram.h"
#include "ui/RobotSignalPanelWidget.h"
#include "ui/RobotSignalCanvasDialog.h"
#include "simulation/RobotProgramSimulator.h"

#include "msg/RobotMessageBus.h"
#include "msg/RobotMessageTopics.h"
#include "events/RobotProgramEvents.h"
#include "events/RobotFrameEvents.h"
#include "events/RobotDataEvents.h"
#include "msg/RobotUndoTypes.h"
#include "ui/RobotPropertyPageIds.h"
#include "ui/properties/RobotSharedPropertyPayloadTypes.h"

#include "device/RobotArmDevice.h"
#include "ui/RobotDeviceTreePanel.h"
#include "ui/RobotImportProgressDialog.h"
#include "io/RobotOcctMeshCache.h"

#include <QFileInfo>
#include <QTimer>
#include <QCoreApplication>
#include <QEventLoop>

#include <QtConcurrent/QtConcurrentRun>

#include <QDir>
#include <QFileInfo>
#include <QFileDialog>
#include <QJsonArray>
#include <QJsonObject>
#include <QJsonValue>
#include <QSet>
#include <QUuid>
#include <QLabel>
#include <QPalette>
#include <QColor>
#include <QStandardPaths>
#include <QUuid>
#include <QVBoxLayout>

namespace
{
    constexpr int kDeviceLibraryDockMinimumWidth = 300;
    constexpr int kDeviceParamsDockMinimumWidth = 360;
    const QString kDevicesRootId = QStringLiteral("__backend_devices__");
    const QString kArmObjectIdPrefix = QStringLiteral("__backend_arm_");
    const QString kArmObjectIdSuffix = QStringLiteral("__");

    void collectArmMeshPaths(const RobotArmLinkVisual& visual, QSet<QString>& paths)
    {
        if (visual.hasMesh && !visual.meshPath.isEmpty())
        {
            paths.insert(visual.meshPath);
        }
    }

    std::vector<std::string> meshPathsForArm(const RobotArmDevice& arm)
    {
        QSet<QString> uniquePaths;
        collectArmMeshPaths(arm.baseLinkVisual(), uniquePaths);
        for (const RobotArmLinkVisual& visual : arm.linkVisuals())
        {
            collectArmMeshPaths(visual, uniquePaths);
        }
        for (const RobotArmLinkVisual& visual : arm.urdfLinkVisuals())
        {
            collectArmMeshPaths(visual, uniquePaths);
        }

        std::vector<std::string> meshPaths;
        meshPaths.reserve(static_cast<size_t>(uniquePaths.size()));
        for (const QString& path : uniquePaths)
        {
            meshPaths.push_back(path.toLocal8Bit().constData());
        }
        return meshPaths;
    }

    QString armObjectIdFromDeviceId(const QString& deviceId)
    {
        return kArmObjectIdPrefix + deviceId + kArmObjectIdSuffix;
    }

    QString deviceIdFromArmObjectId(const QString& objectId)
    {
        if (!objectId.startsWith(kArmObjectIdPrefix) || !objectId.endsWith(kArmObjectIdSuffix))
        {
            return {};
        }
        return objectId.mid(
            kArmObjectIdPrefix.size(),
            objectId.size() - kArmObjectIdPrefix.size() - kArmObjectIdSuffix.size());
    }

    QString jointTypeLabel(RobotUrdfJointType type)
    {
        switch (type)
        {
        case RobotUrdfJointType::Fixed:
            return QStringLiteral("fixed");
        case RobotUrdfJointType::Revolute:
            return QStringLiteral("revolute");
        case RobotUrdfJointType::Continuous:
            return QStringLiteral("continuous");
        case RobotUrdfJointType::Prismatic:
            return QStringLiteral("prismatic");
        }
        return QStringLiteral("unknown");
    }

    QString canonicalSourcePath(const QString& path)
    {
        if (path.isEmpty())
        {
            return {};
        }
        const QString canonical = QFileInfo(path).canonicalFilePath();
        return canonical.isEmpty() ? path : canonical;
    }

    std::shared_ptr<RobotArmDevice> findArmBySourcePath(
        const RobotDeviceRegistry& registry,
        const QString& sourcePath)
    {
        const QString canonical = canonicalSourcePath(sourcePath);
        if (canonical.isEmpty())
        {
            return nullptr;
        }

        for (const auto& device : registry.devices())
        {
            const auto arm = std::dynamic_pointer_cast<RobotArmDevice>(device);
            if (!arm || arm->sourcePath().isEmpty())
            {
                continue;
            }
            if (canonicalSourcePath(arm->sourcePath()) == canonical)
            {
                return arm;
            }
        }
        return nullptr;
    }

    void logArmImportDiagnostics(const std::shared_ptr<RobotArmDevice>& arm)
    {
        if (!arm)
        {
            return;
        }

        RV_LOG_DEBUG(QStringLiteral("[ArmDiag] ===== URDF 导入诊断 ====="));
        RV_LOG_DEBUG(QStringLiteral("[ArmDiag] 设备: %1  id=%2")
            .arg(arm->name(), arm->id()));
        RV_LOG_DEBUG(QStringLiteral("[ArmDiag] 源文件: %1").arg(arm->sourcePath()));
        RV_LOG_DEBUG(QStringLiteral("[ArmDiag] 运动学: %1  根 link=%2  可动关节数=%3")
            .arg(arm->usesUrdfKinematics() ? QStringLiteral("URDF") : QStringLiteral("DH"))
            .arg(arm->urdfRootLinkName())
            .arg(arm->actuatedJointCount()));

        const auto& urdfJoints = arm->urdfJoints();
        RV_LOG_DEBUG(QStringLiteral("[ArmDiag] urdfJoints 数量=%1 (FK/滑条)").arg(urdfJoints.size()));
        for (size_t index = 0; index < urdfJoints.size(); ++index)
        {
            const RobotUrdfJoint& joint = urdfJoints[index];
            const auto tr = joint.origin.translation();
            RV_LOG_DEBUG(QStringLiteral("[ArmDiag]   FK[%1] %2  %3→%4  origin(mm)=(%5,%6,%7)")
                .arg(index)
                .arg(joint.name, joint.parentLink, joint.childLink)
                .arg(tr[0], 0, 'f', 4)
                .arg(tr[1], 0, 'f', 4)
                .arg(tr[2], 0, 'f', 4));
        }

        const auto& sceneJoints = arm->urdfSceneJoints();
        RV_LOG_DEBUG(QStringLiteral("[ArmDiag] urdfSceneJoints 数量=%1 (OSG 场景链)")
            .arg(sceneJoints.size()));
        for (size_t index = 0; index < sceneJoints.size(); ++index)
        {
            const RobotUrdfJoint& joint = sceneJoints[index];
            const auto tr = joint.origin.translation();
            RV_LOG_DEBUG(QStringLiteral("[ArmDiag]   Scene[%1] %2 type=%3  %4→%5  origin(mm)=(%6,%7,%8)")
                .arg(index)
                .arg(joint.name)
                .arg(jointTypeLabel(joint.type))
                .arg(joint.parentLink, joint.childLink)
                .arg(tr[0], 0, 'f', 4)
                .arg(tr[1], 0, 'f', 4)
                .arg(tr[2], 0, 'f', 4));
        }

        const QHash<QString, RobotArmLinkVisual>& linkVisuals = arm->urdfLinkVisuals();
        RV_LOG_DEBUG(QStringLiteral("[ArmDiag] urdfLinkVisuals 数量=%1").arg(linkVisuals.size()));
        for (auto it = linkVisuals.constBegin(); it != linkVisuals.constEnd(); ++it)
        {
            const RobotArmLinkVisual& visual = it.value();
            const bool meshExists = visual.hasMesh && QFileInfo::exists(visual.meshPath);
            RV_LOG_DEBUG(QStringLiteral("[ArmDiag]   link=%1  hasMesh=%2  meshExists=%3  path=%4  scale=(%5,%6,%7)")
                .arg(it.key())
                .arg(visual.hasMesh ? 1 : 0)
                .arg(meshExists ? 1 : 0)
                .arg(visual.meshPath)
                .arg(visual.meshScale[0], 0, 'g', 4)
                .arg(visual.meshScale[1], 0, 'g', 4)
                .arg(visual.meshScale[2], 0, 'g', 4));
        }

        RV_LOG_DEBUG(QStringLiteral("[ArmDiag] linkVisuals(关节序) 数量=%1").arg(arm->linkVisuals().size()));
        for (size_t index = 0; index < arm->linkVisuals().size(); ++index)
        {
            const RobotArmLinkVisual& visual = arm->linkVisuals()[index];
            RV_LOG_DEBUG(QStringLiteral("[ArmDiag]   linkVisuals[%1] link=%2  hasMesh=%3  path=%4")
                .arg(index)
                .arg(visual.linkName)
                .arg(visual.hasMesh ? 1 : 0)
                .arg(visual.meshPath));
        }
        RV_LOG_DEBUG(QStringLiteral("[ArmDiag] ===== 导入诊断结束 ====="));
        RV_LOG_DEBUG(QStringLiteral("[RobWork] 模型将在仿真/IK 首次使用时构建"));
    }
}

RobotDeviceRegistry& RobotDeviceLibraryModule::deviceRegistry()
{
    static RobotDeviceRegistry fallbackRegistry;
    return applicationState_ ? applicationState_->deviceRegistry() : fallbackRegistry;
}

const RobotDeviceRegistry& RobotDeviceLibraryModule::deviceRegistry() const
{
    return const_cast<RobotDeviceLibraryModule*>(this)->deviceRegistry();
}

RobotDeviceLibraryModule::RobotDeviceLibraryModule(QWidget* parent)
    : QWidget(parent)
{
    centralPlaceholder_ = new QWidget;
    auto* placeholderLayout = new QVBoxLayout(centralPlaceholder_);
    auto* placeholderLabel = new QLabel(
        tr("设备库功能通过左侧「设备库」与右侧「设备参数」面板操作，三维视口显示机械臂运动。"));
    placeholderLabel->setWordWrap(true);
    placeholderLayout->addWidget(placeholderLabel);
    placeholderLayout->addStretch();

    deviceTreePanel_ = new RobotDeviceTreePanel;
    armParamsPanel_ = new RobotArmParamsPanel;
    commGatewayClient_ = new RobotCommGatewayClient(this);
    bindingEngine_ = new RobotSignalBindingEngine(commGatewayClient_, this);
    signalPanel_ = new RobotSignalPanelWidget(bindingEngine_, this);
    canvasDialog_ = new RobotSignalCanvasDialog(bindingEngine_, this);
    canvasDialog_->setArmCatalogProvider([this]() {
        QVector<RobotSignalCanvasDialog::ArmCatalogEntry> entries;
        QStringList ids;
        QStringList names;
        armCatalog(&ids, &names);
        for (int index = 0; index < ids.size(); ++index)
        {
            entries.push_back({ids.at(index), names.at(index)});
        }
        return entries;
    });

    armParamsPanel_->setLogicIoHandler([this](RobotMotionInstructionType type, const RobotMotionInstruction& instruction) {
        if (!bindingEngine_)
        {
            return false;
        }
        if (type == RobotMotionInstructionType::On)
        {
            QString error;
            bindingEngine_->writeVirtualSignal(instruction.actionSignal, true, &error);
            return true;
        }
        if (type == RobotMotionInstructionType::Off)
        {
            QString error;
            bindingEngine_->writeVirtualSignal(instruction.actionSignal, false, &error);
            return true;
        }
        if (type == RobotMotionInstructionType::Set)
        {
            QString error;
            bindingEngine_->writeVirtualSignal(
                instruction.actionSignal, QVariant(instruction.actionValue), &error);
            return true;
        }
        if (type == RobotMotionInstructionType::Wait)
        {
            QString error;
            if (instruction.waitMode == RobotWaitMode::Time || instruction.actionSignal.isEmpty())
            {
                return false;
            }
            if (instruction.waitMode == RobotWaitMode::RegisterEqual)
            {
                return bindingEngine_->waitRegisterEqual(
                    instruction.actionSignal, instruction.actionValue, &error);
            }
            return bindingEngine_->waitConditionMet(
                instruction.actionSignal, instruction.actionValue != 0, &error);
        }
        return false;
    });

    connect(signalPanel_, &RobotSignalPanelWidget::sessionEdited, this, &RobotDeviceLibraryModule::onCommSessionEdited);
    connect(signalPanel_, &RobotSignalPanelWidget::endpointEdited, this, &RobotDeviceLibraryModule::onPhysicalEndpointEdited);
    connect(signalPanel_, &RobotSignalPanelWidget::bindingEdited, this, &RobotDeviceLibraryModule::onSignalBindingEdited);
    connect(
        signalPanel_,
        &RobotSignalPanelWidget::virtualSignalEdited,
        this,
        [this](const RobotVirtualSignal& signal, const QVariant& value, bool /*valueChanged*/) {
            onVirtualSignalEdited(signal);
            if (bindingEngine_)
            {
                QString error;
                bindingEngine_->setVirtualSignalValue(signal.id, value, false, &error);
                if (signal.syncMode == RobotVirtualSignalSyncMode::Auto)
                {
                    bindingEngine_->syncVirtualBindings(signal.id, true, &error);
                }
            }
            if (signalPanel_)
            {
                signalPanel_->refreshFromGraph();
            }
        });
    signalPanel_->setArmCatalogProvider([this](QStringList* armIds, QStringList* armNames) {
        armCatalog(armIds, armNames);
    });
    connect(signalPanel_, &RobotSignalPanelWidget::openCanvasRequested, this, &RobotDeviceLibraryModule::openSignalCanvas);
    connect(signalPanel_, &RobotSignalPanelWidget::refreshVirtualsRequested, this, &RobotDeviceLibraryModule::scanVirtualSignalsFromPrograms);
    connect(canvasDialog_, &RobotSignalCanvasDialog::sessionEdited, this, &RobotDeviceLibraryModule::onCommSessionEdited);
    connect(canvasDialog_, &RobotSignalCanvasDialog::endpointEdited, this, &RobotDeviceLibraryModule::onPhysicalEndpointEdited);
    connect(canvasDialog_, &RobotSignalCanvasDialog::bindingEdited, this, &RobotDeviceLibraryModule::onSignalBindingEdited);
    connect(
        canvasDialog_,
        &RobotSignalCanvasDialog::virtualSignalEdited,
        this,
        [this](const RobotVirtualSignal& signal, const QVariant& value, bool /*valueChanged*/) {
            onVirtualSignalEdited(signal);
            if (bindingEngine_)
            {
                QString error;
                bindingEngine_->setVirtualSignalValue(signal.id, value, false, &error);
                if (signal.syncMode == RobotVirtualSignalSyncMode::Auto)
                {
                    bindingEngine_->syncVirtualBindings(signal.id, true, &error);
                }
            }
            if (signalPanel_)
            {
                signalPanel_->refreshFromGraph();
            }
        });

    connect(deviceTreePanel_, &RobotDeviceTreePanel::catalogImportRequested, this, &RobotDeviceLibraryModule::onCatalogImportRequested);
    connect(deviceTreePanel_, &RobotDeviceTreePanel::importArmRequested, this, &RobotDeviceLibraryModule::onImportUrdfRequested);
    connect(armParamsPanel_, &RobotArmParamsPanel::armChanged, this, &RobotDeviceLibraryModule::onArmParamsChanged);
    connect(
        armParamsPanel_,
        &RobotArmParamsPanel::simulationViewportUpdate,
        this,
        [this](const std::shared_ptr<RobotArmDevice>& arm) {
            if (arm)
            {
                Q_EMIT armSimulationPoseUpdated(arm);
            }
        });
    connect(armParamsPanel_, &RobotArmParamsPanel::poseWaypointAdded, this, &RobotDeviceLibraryModule::poseWaypointAdded);
    connect(armParamsPanel_, &RobotArmParamsPanel::poseWaypointBatchAdded, this, &RobotDeviceLibraryModule::poseWaypointBatchAdded);
    connect(armParamsPanel_, &RobotArmParamsPanel::poseWaypointRemoved, this, &RobotDeviceLibraryModule::poseWaypointRemoved);
    connect(
        armParamsPanel_,
        &RobotArmParamsPanel::poseWaypointActivateRequested,
        this,
        &RobotDeviceLibraryModule::poseWaypointActivateRequested);
    connect(
        armParamsPanel_,
        &RobotArmParamsPanel::instructionSelectionCleared,
        this,
        &RobotDeviceLibraryModule::instructionSelectionCleared);
    connect(
        armParamsPanel_,
        &RobotArmParamsPanel::exportProgramRequested,
        this,
        &RobotDeviceLibraryModule::exportProgramRequested);
    connect(armParamsPanel_, &RobotArmParamsPanel::programChanged, this, &RobotDeviceLibraryModule::onArmProgramChanged);
    connect(armParamsPanel_, &RobotArmParamsPanel::frameSetChanged, this, &RobotDeviceLibraryModule::onArmFrameSetChanged);
    connect(
        armParamsPanel_,
        &RobotArmParamsPanel::playFromDataManagerRequested,
        this,
        &RobotDeviceLibraryModule::onPlayFromDataManagerRequested);
    connect(
        armParamsPanel_,
        &RobotArmParamsPanel::simulationStateChanged,
        this,
        &RobotDeviceLibraryModule::programTrajectoryRecordingChanged);
    connect(
        armParamsPanel_,
        &RobotArmParamsPanel::simulationTrajectoryCleared,
        this,
        &RobotDeviceLibraryModule::programTrajectoryCleared);
}

QString RobotDeviceLibraryModule::moduleId() const
{
    return QStringLiteral("devicelibrary");
}

QString RobotDeviceLibraryModule::title() const
{
    return tr("设备库");
}

QWidget* RobotDeviceLibraryModule::centralWidget()
{
    return centralPlaceholder_;
}

QList<RobotWorkspaceModule::DockSpec> RobotDeviceLibraryModule::docks() const
{
    DockSpec library;
    library.title = tr("设备库");
    library.widget = deviceTreePanel_;
    library.area = Qt::LeftDockWidgetArea;
    library.preferredWidth = 320;
    library.tabGroup = QStringLiteral("viewerLeft");

    DockSpec params;
    params.dockId = QStringLiteral("devicelibrary.armProperties");
    params.title = tr("机械臂属性");
    params.widget = armParamsPanel_;
    params.area = Qt::RightDockWidgetArea;
    params.preferredWidth = 360;
    params.tabGroup = QStringLiteral("viewerRight");
    params.role = DockRole::ArmProperties;

    DockSpec signalDock;
    signalDock.title = tr("信号");
    signalDock.widget = signalPanel_;
    signalDock.area = Qt::LeftDockWidgetArea;
    signalDock.preferredWidth = 420;
    signalDock.tabGroup = QStringLiteral("viewerLeft");

    return {library, signalDock, params};
}

void RobotDeviceLibraryModule::setMessageBus(RobotMessageBus* bus)
{
    RobotWorkspaceModule::setMessageBus(bus);
    bindMessageBus();
}

void RobotDeviceLibraryModule::bindMessageBus()
{
    RobotMessageBus* bus = messageBus();
    if (!bus || messageBusBound_)
    {
        return;
    }
    messageBusBound_ = true;

    // 选中侧：面板直接发布到总线，不再经 Module 信号中转。
    connect(armParamsPanel_, &RobotArmParamsPanel::logicInstructionActivateRequested, this,
        [this](int index, const RobotMotionInstruction& instruction) {
            RobotLogicInstructionData data;
            data.index = index;
            data.instruction = instruction;
            publishMessage(
                RobotMessageTopics::propertySelect(RobotPropertyPageIds::LogicInstruction),
                RobotPropertyPayload::make(RobotPropertyPageIds::LogicInstruction, data));
        });
    connect(armParamsPanel_, &RobotArmParamsPanel::callInstructionActivateRequested, this,
        [this](int index,
               const RobotMotionInstruction& instruction,
               const QStringList& programIds,
               const QStringList& programNames) {
            RobotCallInstructionData data;
            data.index = index;
            data.instruction = instruction;
            data.programIds = programIds;
            data.programNames = programNames;
            publishMessage(
                RobotMessageTopics::propertySelect(RobotPropertyPageIds::CallInstruction),
                RobotPropertyPayload::make(RobotPropertyPageIds::CallInstruction, data));
        });
    connect(armParamsPanel_, &RobotArmParamsPanel::frameInstructionActivateRequested, this,
        [this](int index, const RobotMotionInstruction& instruction, const RobotArmFrameSet& frameSet) {
            RobotFrameInstructionData data;
            data.index = index;
            data.instruction = instruction;
            data.frameSet = frameSet;
            publishMessage(
                RobotMessageTopics::propertySelect(RobotPropertyPageIds::FrameInstruction),
                RobotPropertyPayload::make(RobotPropertyPageIds::FrameInstruction, data));
        });
    connect(armParamsPanel_, &RobotArmParamsPanel::armFrameActivateRequested, this,
        [this](const RobotArmFrameEntry& entry) {
            publishMessage(
                RobotMessageTopics::propertySelect(RobotPropertyPageIds::ArmFrame),
                RobotPropertyPayload::make(RobotPropertyPageIds::ArmFrame, entry));
        });
    connect(this, &RobotDeviceLibraryModule::commSessionActivateRequested, this,
        [this](const RobotCommSession& session) {
            publishMessage(
                RobotMessageTopics::propertySelect(RobotPropertyPageIds::CommSession),
                RobotPropertyPayload::make(RobotPropertyPageIds::CommSession, session));
        });
    connect(this, &RobotDeviceLibraryModule::physicalEndpointActivateRequested, this,
        [this](const RobotPhysicalEndpoint& endpoint,
               const QStringList& sessionNames,
               const QStringList& sessionIds) {
            RobotPhysicalEndpointData data;
            data.endpoint = endpoint;
            data.sessionNames = sessionNames;
            data.sessionIds = sessionIds;
            publishMessage(
                RobotMessageTopics::propertySelect(RobotPropertyPageIds::PhysicalEndpoint),
                RobotPropertyPayload::make(RobotPropertyPageIds::PhysicalEndpoint, data));
        });
    connect(this, &RobotDeviceLibraryModule::signalBindingActivateRequested, this,
        [this](const RobotSignalBinding& binding,
               const QStringList& virtualNames,
               const QStringList& virtualIds,
               const QStringList& endpointNames,
               const QStringList& endpointIds) {
            RobotSignalBindingData data;
            data.binding = binding;
            data.virtualNames = virtualNames;
            data.virtualIds = virtualIds;
            data.endpointNames = endpointNames;
            data.endpointIds = endpointIds;
            publishMessage(
                RobotMessageTopics::propertySelect(RobotPropertyPageIds::SignalBinding),
                RobotPropertyPayload::make(RobotPropertyPageIds::SignalBinding, data));
        });
    connect(this, &RobotDeviceLibraryModule::virtualSignalActivateRequested, this,
        [this](const RobotVirtualSignal& signal) {
            RobotVirtualSignalData data;
            data.signal = signal;
            armCatalog(&data.armIds, &data.armNames);
            publishMessage(
                RobotMessageTopics::propertySelect(RobotPropertyPageIds::VirtualSignal),
                RobotPropertyPayload::make(RobotPropertyPageIds::VirtualSignal, data));
        });

    // 回写侧：属性页 commit 由 ApplicationServices 经信息站处理；UI 只订阅 updated。
    bus->subscribeTyped<RobotProgramInstructionUpdatedEvent>(
        RobotMessageTopics::ProgramInstructionUpdated(),
        [this](const RobotProgramInstructionUpdatedEvent& event) {
            if (!armParamsPanel_)
            {
                return;
            }
            switch (event.instruction.type)
            {
            case RobotMotionInstructionType::Call:
                armParamsPanel_->applyCallInstructionEdit(event.index, event.instruction);
                break;
            case RobotMotionInstructionType::SetUserFrame:
            case RobotMotionInstructionType::SetToolFrame:
                armParamsPanel_->applyFrameInstructionEdit(event.index, event.instruction);
                break;
            default:
                armParamsPanel_->applyLogicInstructionEdit(event.index, event.instruction);
                break;
            }
        });
    bus->subscribeTyped<RobotArmFrameUpdatedEvent>(
        RobotMessageTopics::ProgramFrameUpdated(),
        [this](const RobotArmFrameUpdatedEvent& event) {
            if (armParamsPanel_)
            {
                armParamsPanel_->applyArmFrameEdit(event.entry);
            }
        });
    bus->subscribeTyped<RobotCommSession>(
        RobotMessageTopics::CommSessionUpdated(),
        [this](const RobotCommSession& /*session*/) {
            refreshCommUiFromState();
            notifyDirty();
        });
    bus->subscribeTyped<RobotPhysicalEndpoint>(
        RobotMessageTopics::CommEndpointUpdated(),
        [this](const RobotPhysicalEndpoint& /*endpoint*/) {
            refreshCommUiFromState();
            notifyDirty();
        });
    bus->subscribeTyped<RobotSignalBinding>(
        RobotMessageTopics::CommBindingUpdated(),
        [this](const RobotSignalBinding& /*binding*/) {
            refreshCommUiFromState();
            notifyDirty();
        });
    bus->subscribeTyped<RobotVirtualSignalData>(
        RobotMessageTopics::CommVirtualSignalUpdated(),
        [this](const RobotVirtualSignalData& /*data*/) {
            refreshCommUiFromState();
            notifyDirty();
        });

    bindDeviceMessageBus();
    bindUndoBusHandlers();

    connect(this, &RobotDeviceLibraryModule::exportProgramRequested, this, [this]() {
        if (!activeArm_)
        {
            return;
        }
        RobotCommandExportProgramRequest request;
        request.armId = activeArm_->id();
        publishMessage(
            RobotMessageTopics::CommandExportProgramRequest(),
            RobotPropertyPayload::make(QStringLiteral("exportProgram"), request));
    });
}

RobotArmDeviceRef RobotDeviceLibraryModule::armRef(const std::shared_ptr<RobotArmDevice>& arm, bool bump)
{
    RobotArmDeviceRef ref;
    if (!arm)
    {
        return ref;
    }
    ref.armId = arm->id();
    ref.armName = arm->name();
    if (bump)
    {
        ref.revision = deviceRegistry().bumpRevision(ref.armId);
    }
    else
    {
        ref.revision = deviceRegistry().revision(ref.armId);
    }
    return ref;
}

void RobotDeviceLibraryModule::bindDeviceMessageBus()
{
    RobotMessageBus* bus = messageBus();
    if (!bus)
    {
        return;
    }

    const auto publishArmState = [this](const std::shared_ptr<RobotArmDevice>& arm, const QLatin1String& action) {
        if (!arm)
        {
            return;
        }
        RobotArmDeviceState state;
        state.arm = armRef(arm, true);
        state.frameSet = activeFrameSet();
        publishMessage(
            RobotMessageTopics::armTopic(state.arm.armId, action),
            RobotPropertyPayload::make(RobotPropertyPageIds::ArmBasic, state));
    };

    connect(this, &RobotDeviceLibraryModule::armDeviceReady, this,
        [publishArmState](const std::shared_ptr<RobotArmDevice>& arm) {
            publishArmState(arm, RobotMessageTopics::ArmReady());
        });
    connect(this, &RobotDeviceLibraryModule::armDeviceUpdated, this,
        [publishArmState](const std::shared_ptr<RobotArmDevice>& arm) {
            publishArmState(arm, RobotMessageTopics::ArmUpdated());
        });
    connect(this, &RobotDeviceLibraryModule::armDeviceRemoved, this,
        [this](const QString& deviceId) {
            deviceRegistry().clearRevision(deviceId);
            RobotArmDeviceRef ref;
            ref.armId = deviceId;
            publishMessage(
                RobotMessageTopics::armTopic(deviceId, RobotMessageTopics::ArmRemoved()),
                RobotPropertyPayload::make(RobotPropertyPageIds::ArmBasic, ref));
        });
    connect(this, &RobotDeviceLibraryModule::armSimulationPoseUpdated, this,
        [this](const std::shared_ptr<RobotArmDevice>& arm) {
            if (!arm)
            {
                return;
            }
            RobotArmJointState state;
            state.arm = armRef(arm, true);
            state.jointValues = arm->jointValues();
            state.frameSet = activeFrameSet();
            publishMessage(
                RobotMessageTopics::armTopic(state.arm.armId, RobotMessageTopics::ArmSimulationPose()),
                RobotPropertyPayload::make(RobotPropertyPageIds::ArmBasic, state));
        });
    connect(this, &RobotDeviceLibraryModule::armFrameSetChanged, this,
        [this](const QString& armId, const RobotArmFrameSet& frameSet) {
            RobotArmDeviceState state;
            state.arm = armRef(deviceRegistry().armDevice(armId), true);
            if (state.arm.armId.isEmpty())
            {
                state.arm.armId = armId;
            }
            state.frameSet = frameSet;
            publishMessage(
                RobotMessageTopics::armTopic(armId, RobotMessageTopics::ArmFrameSetChanged()),
                RobotPropertyPayload::make(RobotPropertyPageIds::ArmBasic, state));
        });

    // 点位与程序选中：载荷全是值类型，整条链路无句柄。
    connect(this, &RobotDeviceLibraryModule::poseWaypointBatchAdded, this,
        [this](const RobotPoseWaypointBatch& batch) {
            if (!messageBus() || batch.all().empty())
            {
                return;
            }
            const auto payload = RobotPropertyPayload::make(RobotPropertyPageIds::PoseWaypoint, batch);
            if (!undoManager_)
            {
                publishMessage(RobotMessageTopics::PoseWaypointBatchAdded(), payload);
                return;
            }
            RobotUndoManager::InversePublish undoInverse;
            undoInverse.topic = RobotMessageTopics::PoseWaypointBatchRemoved();
            undoInverse.payload = payload;
            RobotUndoManager::InversePublish redoInverse;
            redoInverse.topic = RobotMessageTopics::PoseWaypointBatchAdded();
            redoInverse.payload = payload;
            undoManager_->pushAndPublish(
                messageBus(),
                RobotUndoCommandIds::WaypointAdd,
                RobotMessageTopics::PoseWaypointBatchAdded(),
                moduleId(),
                RobotPropertyPayload(),
                payload,
                QStringLiteral("waypoint.batch|") + batch.all().front().id,
                tr("添加打磨轨迹"),
                batch.all().front().id,
                &undoInverse,
                &redoInverse);
        });
    connect(this, &RobotDeviceLibraryModule::poseWaypointAdded, this,
        [this](const QString& id, const QString& name, const Pose6d& poseMm, const QString& armId) {
            RobotPoseWaypointData data;
            data.id = id;
            data.name = name;
            data.poseMm = poseMm;
            data.armId = armId;
            const auto payload = RobotPropertyPayload::make(RobotPropertyPageIds::PoseWaypoint, data);
            if (undoManager_)
            {
                RobotUndoManager::InversePublish undoInverse;
                undoInverse.topic = RobotMessageTopics::PoseWaypointRemoved();
                undoInverse.payload = RobotPropertyPayload::make(RobotPropertyPageIds::PoseWaypoint, id);
                RobotUndoManager::InversePublish redoInverse;
                redoInverse.topic = RobotMessageTopics::PoseWaypointAdded();
                redoInverse.payload = payload;
                undoManager_->pushAndPublish(
                    messageBus(),
                    RobotUndoCommandIds::WaypointAdd,
                    RobotMessageTopics::PoseWaypointAdded(),
                    moduleId(),
                    RobotPropertyPayload(),
                    payload,
                    QStringLiteral("waypoint.add|") + id,
                    tr("添加运动点位"),
                    id,
                    &undoInverse,
                    &redoInverse);
            }
            else
            {
                publishMessage(RobotMessageTopics::PoseWaypointAdded(), payload);
            }
        });
    connect(this, &RobotDeviceLibraryModule::poseWaypointRemoved, this,
        [this](const QString& id) {
            const RobotPoseWaypointData before = waypointDataForId(id);
            const auto afterPayload = RobotPropertyPayload::make(RobotPropertyPageIds::PoseWaypoint, id);
            if (undoManager_ && !before.id.isEmpty())
            {
                RobotUndoManager::InversePublish undoInverse;
                undoInverse.topic = RobotMessageTopics::PoseWaypointAdded();
                undoInverse.payload = RobotPropertyPayload::make(RobotPropertyPageIds::PoseWaypoint, before);
                RobotUndoManager::InversePublish redoInverse;
                redoInverse.topic = RobotMessageTopics::PoseWaypointRemoved();
                redoInverse.payload = afterPayload;
                undoManager_->pushAndPublish(
                    messageBus(),
                    RobotUndoCommandIds::WaypointRemove,
                    RobotMessageTopics::PoseWaypointRemoved(),
                    moduleId(),
                    RobotPropertyPayload::make(RobotPropertyPageIds::PoseWaypoint, before),
                    afterPayload,
                    QStringLiteral("waypoint.remove|") + id,
                    tr("删除运动点位"),
                    id,
                    &undoInverse,
                    &redoInverse);
            }
            else
            {
                publishMessage(RobotMessageTopics::PoseWaypointRemoved(), afterPayload);
            }
        });
    connect(this, &RobotDeviceLibraryModule::poseWaypointActivateRequested, this,
        [this](const QString& id) {
            publishMessage(
                RobotMessageTopics::PoseWaypointActivated(),
                RobotPropertyPayload::make(RobotPropertyPageIds::PoseWaypoint, id));
        });
    connect(this, &RobotDeviceLibraryModule::instructionSelectionCleared, this,
        [this]() {
            publishMessage(
                RobotMessageTopics::InstructionSelectionCleared(),
                RobotPropertyPayload::make(RobotPropertyPageIds::Empty, QString()));
        });
    connect(this, &RobotDeviceLibraryModule::programTrajectoryRecordingChanged, this,
        [this](bool enabled) {
            publishMessage(
                RobotMessageTopics::ProgramTrajectoryRecording(),
                RobotPropertyPayload::make(RobotPropertyPageIds::Empty, enabled));
        });
    connect(this, &RobotDeviceLibraryModule::programTrajectoryCleared, this,
        [this]() {
            publishMessage(
                RobotMessageTopics::ProgramTrajectoryCleared(),
                RobotPropertyPayload::make(RobotPropertyPageIds::Empty, QString()));
        });

    // 订阅侧：三维视口发来的编辑与播放控制。
    bus->subscribeTyped<RobotPoseWaypointData>(
        RobotMessageTopics::PoseWaypointTransformed(),
        [this](const RobotPoseWaypointData& data) {
            onPoseWaypointTransformed(data.id, data.poseMm, data.armId);
        });
    bus->subscribeTyped<QString>(
        RobotMessageTopics::PoseWaypointSelected(),
        [this](const QString& id) { onPoseWaypointSelected(id); });
    bus->subscribe(
        RobotMessageTopics::ViewportSelectionCleared(),
        [this](const RobotMessageEnvelope&) { clearInstructionSelection(); });
    bus->subscribeTyped<RobotArmJointState>(
        RobotMessageTopics::armTopicAny(RobotMessageTopics::ArmJointsEdited()),
        [this](const RobotArmJointState& state) {
            onArmJointsEdited(deviceRegistry().armDevice(state.arm.armId));
        });
    bus->subscribeTyped<QString>(
        RobotMessageTopics::DataDeviceActivated(),
        [this](const QString& objectId) { onDataManagerDeviceActivated(objectId); });
    bus->subscribeTyped<QString>(
        RobotMessageTopics::DataDeviceDeleteRequested(),
        [this](const QString& objectId) { onDataManagerDeviceDeleteRequested(objectId); });
}

void RobotDeviceLibraryModule::setDataManager(RobotDataManager* manager)
{
    dataManager_ = manager;
    if (!dataManager_)
    {
        return;
    }

    RobotDataObject root;
    root.id = kDevicesRootId;
    root.name = tr("设备库");
    root.side = RobotDataSide::Backend;
    root.kind = RobotDataKind::Collection;
    root.parentId = RobotDataManager::backendRootObjectId();
    dataManager_->upsertObject(root);

    syncCommDataManager();
}

void RobotDeviceLibraryModule::activate()
{
    if (deviceTreePanel_)
    {
        deviceTreePanel_->refreshCatalog();
    }
}

void RobotDeviceLibraryModule::onCatalogImportRequested(const QString& urdfPath)
{
    if (urdfPath.isEmpty())
    {
        return;
    }
    importUrdfFileWithProgress(urdfPath);
}

void RobotDeviceLibraryModule::applyThemeToModule()
{
    const RobotAppTheme::ThemeColors colors = RobotAppTheme::colorsFor(RobotAppTheme::currentTheme());
    if (deviceTreePanel_)
    {
        QPalette palette = deviceTreePanel_->palette();
        palette.setColor(QPalette::Window, QColor(colors.surface));
        deviceTreePanel_->setAutoFillBackground(true);
        deviceTreePanel_->setPalette(palette);
    }
    if (armParamsPanel_)
    {
        QPalette palette = armParamsPanel_->palette();
        palette.setColor(QPalette::Window, QColor(colors.surface));
        palette.setColor(QPalette::Base, QColor(colors.inputBackground));
        palette.setColor(QPalette::Text, QColor(colors.primaryText));
        armParamsPanel_->setAutoFillBackground(true);
        armParamsPanel_->setPalette(palette);
        armParamsPanel_->applyTheme();
    }
    if (signalPanel_)
    {
        QPalette palette = signalPanel_->palette();
        palette.setColor(QPalette::Window, QColor(colors.surface));
        signalPanel_->setAutoFillBackground(true);
        signalPanel_->setPalette(palette);
    }
}

void RobotDeviceLibraryModule::onImportUrdfRequested()
{
    const QString filePath = QFileDialog::getOpenFileName(
        this,
        tr("导入 URDF 机械臂"),
        RobotAppPaths::robotsResourceDir(),
        tr("URDF 标准 (*.urdf);;Xacro (*.xacro);;所有文件 (*.*)"));
    if (filePath.isEmpty())
    {
        return;
    }
    importUrdfFileWithProgress(filePath);
}

void RobotDeviceLibraryModule::importUrdfFileWithProgress(const QString& urdfPath)
{
    if (armImportInProgress_)
    {
        return;
    }
    armImportInProgress_ = true;

    RobotImportProgressDialog progress(this, tr("导入 URDF 机械臂"));
    progress.setStage(0, 3, tr("正在解析 URDF…\n%1").arg(QFileInfo(urdfPath).fileName()));

    std::shared_ptr<RobotArmDevice> arm;
    QString error;
    if (!RobotArmImporter::importFromUrdfFile(urdfPath, arm, &error) || !arm)
    {
        armImportInProgress_ = false;
        progress.finish();
        RV_LOG_ERROR(error);
        return;
    }

    progress.setStage(1, 3, tr("正在读取连杆网格…"));
    const std::vector<std::string> meshPaths = meshPathsForArm(*arm);
    if (!meshPaths.empty())
    {
        QFuture<void> warm = QtConcurrent::run([meshPaths]() {
            RobotOcctMeshCache::warmPaths(meshPaths);
        });
        while (!warm.isFinished())
        {
            QCoreApplication::processEvents(QEventLoop::ExcludeUserInputEvents, 50);
        }
    }

    progress.setStage(2, 3, tr("正在注册设备…"));
    registerArmDevice(arm);
    progress.setStage(3, 3, tr("导入完成"));
    progress.finish();
    armImportInProgress_ = false;
}

void RobotDeviceLibraryModule::onDataManagerDeviceActivated(const QString& objectId)
{
    const QString deviceId = deviceIdFromArmObjectId(objectId);
    if (deviceId.isEmpty())
    {
        return;
    }
    selectArm(deviceRegistry().armDevice(deviceId));
}

void RobotDeviceLibraryModule::onDataManagerDeviceDeleteRequested(const QString& objectId)
{
    const QString deviceId = deviceIdFromArmObjectId(objectId);
    if (!deviceId.isEmpty())
    {
        onDeviceRemoveRequested(deviceId);
    }
}

void RobotDeviceLibraryModule::onDeviceRemoveRequested(const QString& deviceId)
{
    if (deviceId.isEmpty())
    {
        return;
    }

    RobotArmMutationSnapshot snapshot;
    if (undoManager_)
    {
        if (const std::shared_ptr<RobotArmDevice> arm = deviceRegistry().armDevice(deviceId))
        {
            snapshot = buildArmMutationSnapshot(arm);
        }
    }

    removeArmDeviceLocal(deviceId);

    if (undoManager_ && snapshot.isValid())
    {
        RobotArmDeviceRef ref;
        ref.armId = snapshot.armId;
        RobotUndoManager::InversePublish undoInverse;
        undoInverse.topic = RobotMessageTopics::armTopic(snapshot.armId, RobotMessageTopics::ArmReady());
        undoInverse.payload = RobotPropertyPayload::make(RobotPropertyPageIds::ArmBasic, snapshot);
        RobotUndoManager::InversePublish redoInverse;
        redoInverse.topic = RobotMessageTopics::armTopic(snapshot.armId, RobotMessageTopics::ArmRemoved());
        redoInverse.payload = RobotPropertyPayload::make(RobotPropertyPageIds::ArmBasic, ref);
        undoManager_->pushRecord(
            RobotUndoCommandIds::ArmRemove,
            RobotMessageTopics::armTopic(deviceId, RobotMessageTopics::ArmRemoved()),
            RobotPropertyPayload::make(RobotPropertyPageIds::ArmBasic, snapshot),
            RobotPropertyPayload::make(RobotPropertyPageIds::ArmBasic, ref),
            QStringLiteral("arm.remove|") + deviceId,
            tr("删除机械臂"),
            deviceId,
            &undoInverse,
            &redoInverse);
    }

    Q_EMIT armDeviceRemoved(deviceId);
    RV_LOG_INFO(tr("已删除设备: %1").arg(deviceId));
    notifyDirty();
}

void RobotDeviceLibraryModule::onArmParamsChanged()
{
    if (!activeArm_)
    {
        return;
    }
    Q_EMIT armDeviceUpdated(activeArm_);
    notifyDirty();
}

void RobotDeviceLibraryModule::registerArmDevice(const std::shared_ptr<RobotArmDevice>& arm)
{
    if (!arm)
    {
        return;
    }

    bool replacedExisting = false;
    if (!arm->sourcePath().isEmpty())
    {
        if (const auto existing = findArmBySourcePath(deviceRegistry(), arm->sourcePath()))
        {
            arm->setId(existing->id());
            replacedExisting = true;
        }
    }

    if (arm->id().isEmpty())
    {
        arm->setId(QUuid::createUuid().toString(QUuid::WithoutBraces));
    }

    if (replacedExisting)
    {
        Q_EMIT armDeviceRemoved(arm->id());
    }

    deviceRegistry().addDevice(arm);
    if (applicationState_)
    {
        applicationState_->ensureArmData(arm->id());
        applicationState_->setActiveArmId(arm->id());
    }
    upsertDeviceObject(arm);
    selectArm(arm);
    logArmImportDiagnostics(arm);
    RV_LOG_INFO(tr("已导入机械臂: %1").arg(arm->name()));

    if (undoManager_)
    {
        const RobotArmMutationSnapshot snapshot = buildArmMutationSnapshot(arm);
        RobotArmDeviceRef ref;
        ref.armId = arm->id();
        ref.armName = arm->name();
        RobotUndoManager::InversePublish undoInverse;
        undoInverse.topic = RobotMessageTopics::armTopic(arm->id(), RobotMessageTopics::ArmRemoved());
        undoInverse.payload = RobotPropertyPayload::make(RobotPropertyPageIds::ArmBasic, ref);
        RobotUndoManager::InversePublish redoInverse;
        redoInverse.topic = RobotMessageTopics::armTopic(arm->id(), RobotMessageTopics::ArmReady());
        redoInverse.payload = RobotPropertyPayload::make(RobotPropertyPageIds::ArmBasic, snapshot);
        undoManager_->pushRecord(
            RobotUndoCommandIds::ArmImport,
            RobotMessageTopics::armTopic(arm->id(), RobotMessageTopics::ArmReady()),
            RobotPropertyPayload(),
            RobotPropertyPayload::make(RobotPropertyPageIds::ArmBasic, snapshot),
            QStringLiteral("arm.import|") + arm->id(),
            tr("导入机械臂"),
            arm->id(),
            &undoInverse,
            &redoInverse);
    }

    notifyDirty();
}

void RobotDeviceLibraryModule::selectArm(const std::shared_ptr<RobotArmDevice>& arm)
{
    const bool sameArm = activeArm_ && arm && activeArm_->id() == arm->id();
    activeArm_ = arm;
    if (arm)
    {
        armParamsPanel_->bindArm(arm);

        // 从数据管理器恢复该臂下的程序（重选同一臂时不丢指令）。
        RobotArmProgramSet stored;
        RobotArmFrameSet storedFrames;
        QString loadError;
        if (dataManager_ &&
            RobotDeviceProgramData::loadArmProgramDataFromDataManager(
                dataManager_,
                arm->id(),
                stored,
                storedFrames,
                &loadError))
        {
            RobotDeviceProgramData::migrateArmProgramBundle(stored, storedFrames, arm->endEffectorPose());
            armParamsPanel_->restoreProgramSet(stored);
            armParamsPanel_->restoreFrameSet(storedFrames);
            if (!sameArm)
            {
                armParamsPanel_->refreshActiveProgramWaypoints();
                RV_LOG_INFO(QStringLiteral("[程序] 已从数据管理器恢复程序集: %1 个")
                    .arg(stored.programCount()));
            }
            Q_EMIT armFrameSetChanged(arm->id(), storedFrames);
        }
        else if (!sameArm)
        {
            syncActiveArmProgramData(armParamsPanel_->programSet(), armParamsPanel_->frameSet());
        }

        QTimer::singleShot(0, this, [this, arm]() {
            Q_EMIT armDeviceReady(arm);
        });
    }
    else
    {
        armParamsPanel_->clearArm();
    }
    Q_EMIT activeArmPresenceChanged(activeArm_ != nullptr);
}

void RobotDeviceLibraryModule::upsertDeviceObject(const std::shared_ptr<RobotArmDevice>& arm)
{
    if (!dataManager_ || !arm)
    {
        return;
    }

    RobotDataObject object;
    object.id = armObjectIdFromDeviceId(arm->id());
    object.name = arm->name();
    object.side = RobotDataSide::Backend;
    object.kind = RobotDataKind::RobotArm;
    object.parentId = kDevicesRootId;
    object.sourcePath = arm->sourcePath();
    object.metadata.insert(
        QStringLiteral("RobWork"),
        arm->robWorkModelStatus().isEmpty()
            ? QStringLiteral("待加载")
            : arm->robWorkModelStatus());
    dataManager_->upsertObject(object);

    // 仅在尚无程序节点时创建空程序，避免覆盖已有指令树。
    if (!dataManager_->objectById(RobotDeviceProgramData::programObjectId(arm->id())).isValid())
    {
        RobotDeviceProgramData::syncArmProgramData(
            dataManager_,
            arm->id(),
            arm->name(),
            RobotArmProgramSet::createDefault(),
            RobotArmFrameSet::createDefault());
    }
}

void RobotDeviceLibraryModule::syncActiveArmProgramData(
    const RobotArmProgramSet& programSet,
    const RobotArmFrameSet& frameSet)
{
    if (!dataManager_ || !activeArm_)
    {
        return;
    }
    RobotDeviceProgramData::syncArmProgramData(
        dataManager_,
        activeArm_->id(),
        activeArm_->name(),
        programSet,
        frameSet);
}

void RobotDeviceLibraryModule::syncActiveArmProgram(const RobotArmProgramSet& programSet)
{
    syncActiveArmProgramData(programSet, armParamsPanel_ ? armParamsPanel_->frameSet() : RobotArmFrameSet::createDefault());
}

void RobotDeviceLibraryModule::syncActiveArmFrameSet(const RobotArmFrameSet& frameSet)
{
    syncActiveArmProgramData(
        armParamsPanel_ ? armParamsPanel_->programSet() : RobotArmProgramSet::createDefault(),
        frameSet);
}

void RobotDeviceLibraryModule::onArmProgramChanged(const RobotArmProgramSet& programSet)
{
    if (applicationState_ && activeArm_)
    {
        applicationState_->programSetRef(activeArm_->id()) = programSet;
        applicationState_->setActiveArmId(activeArm_->id());
    }
    syncActiveArmProgram(programSet);
    scanVirtualSignalsFromPrograms();
    notifyDirty();
}

void RobotDeviceLibraryModule::onArmFrameSetChanged(const RobotArmFrameSet& frameSet)
{
    if (applicationState_ && activeArm_)
    {
        applicationState_->frameSetRef(activeArm_->id()) = frameSet;
        applicationState_->setActiveArmId(activeArm_->id());
    }
    syncActiveArmFrameSet(frameSet);
    if (activeArm_)
    {
        Q_EMIT armFrameSetChanged(activeArm_->id(), frameSet);
    }
    notifyDirty();
}

int RobotDeviceLibraryModule::appendLinearPoses(
    const std::vector<Pose6d>& posesMm,
    QString* errorMessage)
{
    if (!armParamsPanel_)
    {
        if (errorMessage)
        {
            *errorMessage = tr("机械臂参数面板未就绪");
        }
        return -1;
    }
    if (!activeArm_)
    {
        if (errorMessage)
        {
            *errorMessage = tr("请先在设备库中选择活动机械臂");
        }
        return -1;
    }
    if (posesMm.empty())
    {
        if (errorMessage)
        {
            *errorMessage = tr("位姿序列为空，未写入程序");
        }
        return -1;
    }

    const int added = armParamsPanel_->appendLinearPoses(posesMm);
    if (added <= 0)
    {
        if (errorMessage)
        {
            *errorMessage = tr("写入 LIN 失败");
        }
        return -1;
    }
    return added;
}

int RobotDeviceLibraryModule::appendPolishingTrajectory(
    const std::vector<Pose6d>& approachMm,
    const std::vector<Pose6d>& machiningMm,
    const std::vector<Pose6d>& retractMm,
    QString* errorMessage)
{
    if (!armParamsPanel_)
    {
        if (errorMessage)
        {
            *errorMessage = tr("机械臂参数面板未就绪");
        }
        return -1;
    }
    if (!activeArm_)
    {
        if (errorMessage)
        {
            *errorMessage = tr("请先在设备库中选择活动机械臂");
        }
        return -1;
    }
    if (approachMm.empty() && machiningMm.empty() && retractMm.empty())
    {
        if (errorMessage)
        {
            *errorMessage = tr("位姿序列为空，未写入程序");
        }
        return -1;
    }

    const int added = armParamsPanel_->appendPolishingTrajectory(
        approachMm,
        machiningMm,
        retractMm);
    if (added <= 0)
    {
        if (errorMessage)
        {
            *errorMessage = tr("写入 LIN 失败");
        }
        return -1;
    }
    return added;
}

void RobotDeviceLibraryModule::onPoseWaypointTransformed(
    const QString& id,
    const Pose6d& poseMm,
    const QString& armId)
{
    if (armParamsPanel_)
    {
        armParamsPanel_->applyPoseWaypointTransform(id, poseMm, armId);
    }
}

void RobotDeviceLibraryModule::onPoseWaypointSelected(const QString& id)
{
    if (armParamsPanel_)
    {
        armParamsPanel_->highlightPoseWaypoint(id);
    }
}

void RobotDeviceLibraryModule::onLogicInstructionEdited(
    int index,
    const RobotMotionInstruction& instruction)
{
    if (armParamsPanel_)
    {
        armParamsPanel_->applyLogicInstructionEdit(index, instruction);
    }
}

void RobotDeviceLibraryModule::onCallInstructionEdited(
    int index,
    const RobotMotionInstruction& instruction)
{
    if (armParamsPanel_)
    {
        armParamsPanel_->applyCallInstructionEdit(index, instruction);
    }
}

void RobotDeviceLibraryModule::onFrameInstructionEdited(
    int index,
    const RobotMotionInstruction& instruction)
{
    if (armParamsPanel_)
    {
        armParamsPanel_->applyFrameInstructionEdit(index, instruction);
    }
}

void RobotDeviceLibraryModule::onArmFrameEdited(const RobotArmFrameEntry& entry)
{
    if (armParamsPanel_)
    {
        armParamsPanel_->applyArmFrameEdit(entry);
    }
}

void RobotDeviceLibraryModule::onArmJointsEdited(const std::shared_ptr<RobotArmDevice>& arm)
{
    if (!arm || !armParamsPanel_ || !activeArm_ || arm->id() != activeArm_->id())
    {
        return;
    }
    armParamsPanel_->refreshFromArm();
    notifyDirty();
}

void RobotDeviceLibraryModule::clearInstructionSelection()
{
    if (armParamsPanel_)
    {
        armParamsPanel_->clearInstructionSelection();
    }
}

RobotArmProgramSet RobotDeviceLibraryModule::activeProgramSet() const
{
    if (applicationState_ && activeArm_)
    {
        return applicationState_->programSet(activeArm_->id());
    }
    return armParamsPanel_ ? armParamsPanel_->programSet() : RobotArmProgramSet::createDefault();
}

RobotArmFrameSet RobotDeviceLibraryModule::activeFrameSet() const
{
    if (applicationState_ && activeArm_)
    {
        return applicationState_->frameSet(activeArm_->id());
    }
    return armParamsPanel_ ? armParamsPanel_->frameSet() : RobotArmFrameSet::createDefault();
}

void RobotDeviceLibraryModule::onProgramPlayRequested()
{
    if (armParamsPanel_)
    {
        armParamsPanel_->onProgramPlayClicked();
    }
}

void RobotDeviceLibraryModule::onProgramPauseRequested()
{
    if (armParamsPanel_)
    {
        armParamsPanel_->onProgramPauseClicked();
    }
}

void RobotDeviceLibraryModule::onProgramStopRequested()
{
    if (armParamsPanel_)
    {
        armParamsPanel_->onProgramStopClicked();
    }
}

void RobotDeviceLibraryModule::onProgramPlaybackSpeedChanged(double speed)
{
    if (armParamsPanel_)
    {
        armParamsPanel_->setPlaybackSpeed(speed);
    }
}

void RobotDeviceLibraryModule::playActiveArmProgramFromDataManager()
{
    if (!armParamsPanel_ || !activeArm_)
    {
        return;
    }

    // 面板里的程序就是刚同步进数据管理器的那一份，直接仿真，避免再把整包 JSON 解析回来。
    armParamsPanel_->playProgram(armParamsPanel_->programSet());
}

void RobotDeviceLibraryModule::onPlayFromDataManagerRequested()
{
    playActiveArmProgramFromDataManager();
}

namespace
{
    // URDF 包根目录：常见布局是 <pkg>/urdf/robot.urdf + <pkg>/meshes/*，
    // 这时整包内嵌才能保证网格引用不断。
    QDir urdfPackageRoot(const QString& urdfFilePath)
    {
        const QFileInfo info(urdfFilePath);
        QDir dir = info.absoluteDir();
        if (dir.dirName().compare(QStringLiteral("urdf"), Qt::CaseInsensitive) == 0)
        {
            QDir parent = dir;
            if (parent.cdUp())
            {
                return parent;
            }
        }
        return dir;
    }

    QJsonArray jointValuesToJson(const std::vector<double>& values)
    {
        QJsonArray array;
        for (const double value : values)
        {
            array.append(value);
        }
        return array;
    }

    std::vector<double> jointValuesFromJson(const QJsonArray& array)
    {
        std::vector<double> values;
        values.reserve(static_cast<size_t>(array.size()));
        for (const QJsonValue& value : array)
        {
            values.push_back(value.toDouble());
        }
        return values;
    }
}

bool RobotDeviceLibraryModule::saveToProject(RobotJunProjectWriter& writer, QString& errorMessage)
{
    errorMessage.clear();

    QJsonArray devicesArray;
    QJsonArray programsArray;

    for (const auto& device : deviceRegistry().devices())
    {
        const auto arm = std::dynamic_pointer_cast<RobotArmDevice>(device);
        if (!arm)
        {
            continue;
        }

        const QString safeId = RobotJun::sanitizeEntryName(arm->id());
        QJsonObject entry = arm->toJson();

        // URDF 包整包内嵌，重开工程时不依赖原始磁盘路径。
        if (!arm->sourcePath().isEmpty() && QFileInfo::exists(arm->sourcePath()))
        {
            const QDir packageRoot = urdfPackageRoot(arm->sourcePath());
            const QString packagePrefix = RobotJun::devicesPrefix() + safeId + QStringLiteral("/package");
            if (!writer.putDirectory(packagePrefix, packageRoot.absolutePath()))
            {
                errorMessage = writer.errorString();
                return false;
            }
            entry.insert(QStringLiteral("packagePrefix"), packagePrefix);
            entry.insert(
                QStringLiteral("urdfRelativePath"),
                packageRoot.relativeFilePath(QFileInfo(arm->sourcePath()).absoluteFilePath()));
        }
        else
        {
            RV_LOG_WARN(tr("保存工程：机械臂 %1 的 URDF 源文件不存在，仅保存参数").arg(arm->name()));
        }

        devicesArray.append(entry);

        RobotArmProgramSet programSet;
        RobotArmFrameSet frameSet;
        QString programError;
        if (dataManager_ &&
            RobotDeviceProgramData::loadArmProgramDataFromDataManager(
                dataManager_, arm->id(), programSet, frameSet, &programError))
        {
            QJsonObject programEntry;
            programEntry.insert(QStringLiteral("deviceId"), arm->id());
            programEntry.insert(
                QStringLiteral("programSet"),
                RobotDeviceProgramData::armProgramBundleToJson(programSet, frameSet));
            programEntry.insert(
                QStringLiteral("instructions"),
                RobotDeviceProgramData::programToJson(programSet.activeProgram()));
            programsArray.append(programEntry);
        }
    }

    QJsonObject devicesRoot;
    devicesRoot.insert(QStringLiteral("arms"), devicesArray);
    if (!writer.putJson(RobotJun::devicesEntry(), devicesRoot))
    {
        errorMessage = writer.errorString();
        return false;
    }

    QJsonObject programsRoot;
    programsRoot.insert(QStringLiteral("programs"), programsArray);
    if (!writer.putJson(RobotJun::programsEntry(), programsRoot))
    {
        errorMessage = writer.errorString();
        return false;
    }

    writer.markSection(RobotJun::deviceSection());
    writer.markSection(RobotJun::programSection());

    if (bindingEngine_)
    {
        if (!writer.putJson(RobotJun::commEntry(), bindingEngine_->graph().toJson()))
        {
            errorMessage = writer.errorString();
            return false;
        }
        writer.markSection(RobotJun::commSection());
    }
    return true;
}

bool RobotDeviceLibraryModule::loadFromProject(RobotJunProjectReader& reader, QString& errorMessage)
{
    errorMessage.clear();
    if (!reader.hasSection(RobotJun::deviceSection()))
    {
        return true;
    }

    bool devicesOk = false;
    const QJsonObject devicesRoot = reader.jsonObject(RobotJun::devicesEntry(), &devicesOk);
    if (!devicesOk)
    {
        errorMessage = tr("工程包缺少设备数据：%1").arg(RobotJun::devicesEntry());
        return false;
    }

    int restored = 0;
    const QJsonArray arms = devicesRoot.value(QStringLiteral("arms")).toArray();
    for (const QJsonValue& value : arms)
    {
        QString armError;
        if (restoreProjectArm(reader, value.toObject(), armError))
        {
            ++restored;
        }
        else
        {
            RV_LOG_WARN(tr("加载工程：%1").arg(armError));
        }
    }

    // 程序依赖设备已就位，故在所有臂恢复之后再回填。
    if (reader.hasSection(RobotJun::programSection()))
    {
        const QJsonObject programsRoot = reader.jsonObject(RobotJun::programsEntry());
        const QJsonArray programs = programsRoot.value(QStringLiteral("programs")).toArray();
        for (const QJsonValue& value : programs)
        {
            RobotArmProgramSet programSet;
            RobotArmFrameSet frameSet = RobotArmFrameSet::createDefault();
            const QJsonObject entry = value.toObject();
            const QString deviceId = entry.value(QStringLiteral("deviceId")).toString();
            const auto arm = deviceRegistry().armDevice(deviceId);
            if (!arm)
            {
                continue;
            }

            if (entry.contains(QStringLiteral("programSet")))
            {
                const QJsonObject bundle = entry.value(QStringLiteral("programSet")).toObject();
                if (bundle.contains(QStringLiteral("frameSet")))
                {
                    RobotDeviceProgramData::armProgramBundleFromJson(bundle, programSet, frameSet, nullptr);
                }
                else
                {
                    RobotDeviceProgramData::programSetFromJson(bundle, programSet, nullptr);
                }
            }
            else
            {
                RobotRobotProgram legacyProgram;
                RobotDeviceProgramData::programFromJson(
                    entry.value(QStringLiteral("instructions")).toArray(), legacyProgram);
                programSet = RobotArmProgramSet::createDefault();
                if (RobotArmProgramEntry* mainEntry = programSet.findEntry(RobotArmProgramSet::mainProgramId()))
                {
                    mainEntry->program = legacyProgram;
                }
            }

            RobotDeviceProgramData::syncArmProgramData(dataManager_, deviceId, arm->name(), programSet, frameSet);
            if (applicationState_)
            {
                applicationState_->programSetRef(deviceId) = programSet;
                applicationState_->frameSetRef(deviceId) = frameSet;
            }
            emitActiveProgramWaypoints(deviceId);
            Q_EMIT armFrameSetChanged(deviceId, frameSet);

            if (activeArm_ && activeArm_->id() == deviceId && armParamsPanel_)
            {
                armParamsPanel_->restoreProgramSet(programSet);
                armParamsPanel_->restoreFrameSet(frameSet);
                armParamsPanel_->refreshActiveProgramWaypoints();
            }
        }
    }

    RV_LOG_INFO(tr("已从工程恢复 %1 台设备").arg(restored));

    if (reader.hasSection(RobotJun::commSection()) && bindingEngine_)
    {
        bool commOk = false;
        const QJsonObject commObject = reader.jsonObject(RobotJun::commEntry(), &commOk);
        if (commOk)
        {
            const RobotSignalGraph graph = RobotSignalGraph::fromJson(commObject);
            bindingEngine_->setGraph(graph);
            if (applicationState_)
            {
                applicationState_->signalGraph() = graph;
            }
            if (signalPanel_)
            {
                signalPanel_->refreshFromGraph();
            }
            scanVirtualSignalsFromPrograms();
            syncCommDataManager();
        }
    }
    else
    {
        scanVirtualSignalsFromPrograms();
    }

    return true;
}

QString RobotDeviceLibraryModule::junExtractRoot() const
{
    const QString base = QStandardPaths::writableLocation(QStandardPaths::TempLocation);
    const QString prefix = junExtractPrefix_.isEmpty() ? QStringLiteral("default") : junExtractPrefix_;
    return QDir(base).absoluteFilePath(QStringLiteral("RobotJun/%1").arg(prefix));
}

void RobotDeviceLibraryModule::cleanupJunExtractDir() const
{
    if (junExtractPrefix_.isEmpty())
    {
        return;
    }
    QDir(junExtractRoot()).removeRecursively();
}

void RobotDeviceLibraryModule::resetProjectData()
{
    const auto devices = deviceRegistry().devices();
    for (const auto& device : devices)
    {
        if (!device)
        {
            continue;
        }
        const QString deviceId = device->id();
        if (dataManager_)
        {
            dataManager_->removeObject(armObjectIdFromDeviceId(deviceId));
        }
        Q_EMIT armDeviceRemoved(deviceId);
    }

    deviceRegistry().clear();
    if (applicationState_)
    {
        applicationState_->clear();
    }
    activeArm_.reset();
    if (armParamsPanel_)
    {
        armParamsPanel_->clearArm();
    }
    if (bindingEngine_)
    {
        bindingEngine_->setGraph(RobotSignalGraph());
        if (signalPanel_)
        {
            signalPanel_->refreshFromGraph();
        }
        syncCommDataManager();
    }
    Q_EMIT activeArmPresenceChanged(false);
}

bool RobotDeviceLibraryModule::restoreProjectArm(
    RobotJunProjectReader& reader,
    const QJsonObject& entry,
    QString& errorMessage)
{
    const QString deviceId = entry.value(QStringLiteral("id")).toString();
    const QString name = entry.value(QStringLiteral("name")).toString();
    if (deviceId.isEmpty())
    {
        errorMessage = tr("设备条目缺少 id");
        return false;
    }

    // 优先用包内嵌的 URDF；缺失时退回原始磁盘路径。
    QString urdfPath;
    const QString packagePrefix = entry.value(QStringLiteral("packagePrefix")).toString();
    const QString urdfRelativePath = entry.value(QStringLiteral("urdfRelativePath")).toString();
    if (!packagePrefix.isEmpty() && !urdfRelativePath.isEmpty())
    {
        const QString destination = QDir(junExtractRoot())
                                        .absoluteFilePath(RobotJun::sanitizeEntryName(deviceId));
        QString extractError;
        if (reader.extractTo(packagePrefix, destination, extractError) < 0)
        {
            errorMessage = tr("解包机械臂 %1 失败：%2").arg(name, extractError);
            return false;
        }
        urdfPath = QDir(destination).absoluteFilePath(urdfRelativePath);
    }
    if (urdfPath.isEmpty() || !QFileInfo::exists(urdfPath))
    {
        urdfPath = entry.value(QStringLiteral("sourcePath")).toString();
    }
    if (urdfPath.isEmpty() || !QFileInfo::exists(urdfPath))
    {
        errorMessage = tr("机械臂 %1 的 URDF 不可用").arg(name);
        return false;
    }

    std::shared_ptr<RobotArmDevice> arm;
    QString importError;
    if (!RobotArmImporter::importFromUrdfFile(urdfPath, arm, &importError) || !arm)
    {
        errorMessage = tr("导入机械臂 %1 失败：%2").arg(name, importError);
        return false;
    }

    arm->setId(deviceId);
    arm->applyStateFromJson(entry);

    deviceRegistry().addDevice(arm);
    upsertDeviceObject(arm);
    selectArm(arm);
    return true;
}

void RobotDeviceLibraryModule::emitProgramWaypoints(
    const QString& armId,
    const RobotRobotProgram& program)
{
    for (const RobotMotionInstruction& instruction : program.instructions())
    {
        if (!robotInstructionIsMotion(instruction.type))
        {
            continue;
        }
        if (!instruction.sceneObjectId.isEmpty())
        {
            Q_EMIT poseWaypointAdded(
                instruction.sceneObjectId,
                instruction.name,
                instruction.target,
                armId);
        }
        if (instruction.type == RobotMotionInstructionType::Circular &&
            !instruction.viaSceneObjectId.isEmpty())
        {
            Q_EMIT poseWaypointAdded(
                instruction.viaSceneObjectId,
                instruction.name + QStringLiteral("_via"),
                instruction.via,
                armId);
        }
    }
}

void RobotDeviceLibraryModule::emitActiveProgramWaypoints(const QString& armId)
{
    RobotArmProgramSet programSet;
    if (dataManager_ &&
        RobotDeviceProgramData::loadProgramSetFromDataManager(dataManager_, armId, programSet, nullptr))
    {
        emitProgramWaypoints(armId, programSet.activeProgram());
    }
}

void RobotDeviceLibraryModule::scanVirtualSignalsFromPrograms()
{
    if (!bindingEngine_ || !dataManager_)
    {
        return;
    }

    QHash<QString, RobotVirtualSignal> discovered;
    for (const auto& device : deviceRegistry().devices())
    {
        const auto arm = std::dynamic_pointer_cast<RobotArmDevice>(device);
        if (!arm)
        {
            continue;
        }

        RobotArmProgramSet programSet;
        if (!RobotDeviceProgramData::loadProgramSetFromDataManager(dataManager_, arm->id(), programSet, nullptr))
        {
            continue;
        }

        for (const RobotMotionInstruction& instruction : programSet.activeProgram().instructions())
        {
            if (!robotInstructionIsLogic(instruction.type) || instruction.actionSignal.isEmpty())
            {
                continue;
            }

            const QString dedupKey = QStringLiteral("%1|%2").arg(arm->id(), instruction.actionSignal);
            if (!discovered.contains(dedupKey))
            {
                RobotVirtualSignal signal;
                signal.name = instruction.actionSignal;
                signal.armId = arm->id();
                signal.sourceRef = QStringLiteral("%1 / %2").arg(arm->name(), instruction.name);
                signal.origin = RobotVirtualSignalOrigin::Program;
                signal.syncMode = RobotVirtualSignalSyncMode::Auto;
                if (instruction.type == RobotMotionInstructionType::Set ||
                    instruction.waitMode == RobotWaitMode::RegisterEqual)
                {
                    signal.dataType = RobotCommDataType::Int;
                }
                discovered.insert(dedupKey, signal);
            }
        }
    }

    RobotSignalGraph graph = bindingEngine_->graph();
    QHash<QString, RobotVirtualSignal> merged;
    for (const RobotVirtualSignal& existing : graph.virtualSignals)
    {
        if (existing.origin == RobotVirtualSignalOrigin::Manual)
        {
            const QString key = existing.armId.isEmpty()
                ? QStringLiteral("|%1").arg(existing.name)
                : QStringLiteral("%1|%2").arg(existing.armId, existing.name);
            merged.insert(key, existing);
        }
    }

    for (auto it = discovered.constBegin(); it != discovered.constEnd(); ++it)
    {
        RobotVirtualSignal signal = it.value();
        const RobotVirtualSignal* previous = graph.findVirtualByArmAndName(signal.armId, signal.name);
        if (previous)
        {
            signal.id = previous->id;
            signal.syncMode = previous->syncMode;
            if (previous->origin == RobotVirtualSignalOrigin::Manual)
            {
                continue;
            }
        }
        else
        {
            signal.id = QUuid::createUuid().toString(QUuid::WithoutBraces);
        }
        merged.insert(it.key(), signal);
    }

    graph.virtualSignals = merged.values().toVector();
    bindingEngine_->setGraph(graph);
    if (signalPanel_)
    {
        signalPanel_->refreshFromGraph();
    }
    if (canvasDialog_ && canvasDialog_->isVisible())
    {
        canvasDialog_->refreshFromGraph();
    }
    syncCommDataManager();
}

void RobotDeviceLibraryModule::armCatalog(QStringList* armIds, QStringList* armNames) const
{
    if (!armIds || !armNames)
    {
        return;
    }
    armIds->clear();
    armNames->clear();
    for (const auto& device : deviceRegistry().devices())
    {
        const auto arm = std::dynamic_pointer_cast<RobotArmDevice>(device);
        if (!arm)
        {
            continue;
        }
        armIds->append(arm->id());
        armNames->append(arm->name());
    }
}

void RobotDeviceLibraryModule::syncCommDataManager()
{
    if (!dataManager_ || !bindingEngine_)
    {
        return;
    }

    const QString commRootId = QStringLiteral("__comm_root__");
    RobotDataObject root;
    root.id = commRootId;
    root.name = tr("通讯");
    root.side = RobotDataSide::Backend;
    root.kind = RobotDataKind::Collection;
    root.parentId = RobotDataManager::backendRootObjectId();
    dataManager_->upsertObject(root);

    const RobotSignalGraph& graph = bindingEngine_->graph();
    for (const RobotCommSession& session : graph.sessions)
    {
        RobotDataObject object;
        object.id = QStringLiteral("__comm_session_%1__").arg(session.id);
        object.name = session.name;
        object.side = RobotDataSide::Backend;
        object.kind = RobotDataKind::Session;
        object.parentId = commRootId;
        object.metadata.insert(QStringLiteral("driver"), session.driver);
        object.metadata.insert(QStringLiteral("host"), session.host);
        object.metadata.insert(QStringLiteral("role"), robotCommRoleToString(session.role));
        dataManager_->upsertObject(object);

        for (const RobotPhysicalEndpoint& endpoint : graph.endpoints)
        {
            if (endpoint.sessionId != session.id)
            {
                continue;
            }
            RobotDataObject endpointObject;
            endpointObject.id = QStringLiteral("__comm_endpoint_%1__").arg(endpoint.id);
            endpointObject.name = endpoint.name;
            endpointObject.side = RobotDataSide::Backend;
            endpointObject.kind = RobotDataKind::Session;
            endpointObject.parentId = object.id;
            endpointObject.metadata.insert(QStringLiteral("address"), endpoint.address);
            dataManager_->upsertObject(endpointObject);
        }
    }

    for (const RobotVirtualSignal& signal : graph.virtualSignals)
    {
        RobotDataObject object;
        object.id = QStringLiteral("__comm_virtual_%1__").arg(signal.id);
        object.name = signal.name;
        object.side = RobotDataSide::Backend;
        object.kind = RobotDataKind::Session;
        object.parentId = commRootId;
        object.metadata.insert(QStringLiteral("origin"), robotVirtualSignalOriginToString(signal.origin));
        dataManager_->upsertObject(object);
    }

    for (const RobotSignalBinding& binding : graph.bindings)
    {
        const RobotVirtualSignal* source = graph.findVirtualSignal(binding.sourceId);
        const RobotPhysicalEndpoint* sourceEndpoint = graph.findEndpoint(binding.sourceId);
        const RobotVirtualSignal* target = graph.findVirtualSignal(binding.targetId);
        const RobotPhysicalEndpoint* targetEndpoint = graph.findEndpoint(binding.targetId);
        RobotDataObject object;
        object.id = QStringLiteral("__comm_binding_%1__").arg(binding.id);
        object.name = QStringLiteral("%1 → %2")
                          .arg(source ? source->name : (sourceEndpoint ? sourceEndpoint->name : binding.sourceId),
                               target ? target->name : (targetEndpoint ? targetEndpoint->name : binding.targetId));
        object.side = RobotDataSide::Backend;
        object.kind = RobotDataKind::Session;
        object.parentId = commRootId;
        dataManager_->upsertObject(object);
    }
}

void RobotDeviceLibraryModule::upsertCommSession(const RobotCommSession& session)
{
    if (!bindingEngine_)
    {
        return;
    }
    RobotSignalGraph graph = bindingEngine_->graph();
    bool replaced = false;
    for (RobotCommSession& existing : graph.sessions)
    {
        if (existing.id == session.id)
        {
            existing = session;
            replaced = true;
            break;
        }
    }
    if (!replaced)
    {
        graph.sessions.push_back(session);
    }
    bindingEngine_->setGraph(graph);
    if (applicationState_)
    {
        applicationState_->signalGraph() = graph;
    }
    syncCommDataManager();
    if (signalPanel_)
    {
        signalPanel_->refreshFromGraph();
    }
}

void RobotDeviceLibraryModule::upsertCommEndpoint(const RobotPhysicalEndpoint& endpoint)
{
    if (!bindingEngine_)
    {
        return;
    }
    RobotSignalGraph graph = bindingEngine_->graph();
    bool replaced = false;
    for (RobotPhysicalEndpoint& existing : graph.endpoints)
    {
        if (existing.id == endpoint.id)
        {
            existing = endpoint;
            replaced = true;
            break;
        }
    }
    if (!replaced)
    {
        graph.endpoints.push_back(endpoint);
    }
    bindingEngine_->setGraph(graph);
    bindingEngine_->refreshSubscriptions();
    if (applicationState_)
    {
        applicationState_->signalGraph() = graph;
    }
    syncCommDataManager();
    if (signalPanel_)
    {
        signalPanel_->refreshFromGraph();
    }
}

void RobotDeviceLibraryModule::upsertCommBinding(const RobotSignalBinding& binding)
{
    if (!bindingEngine_)
    {
        return;
    }
    RobotSignalGraph graph = bindingEngine_->graph();
    bool replaced = false;
    for (RobotSignalBinding& existing : graph.bindings)
    {
        if (existing.id == binding.id)
        {
            existing = binding;
            replaced = true;
            break;
        }
    }
    if (!replaced)
    {
        graph.bindings.push_back(binding);
    }
    bindingEngine_->setGraph(graph);
    bindingEngine_->syncBinding(binding, false, nullptr);
    if (applicationState_)
    {
        applicationState_->signalGraph() = graph;
    }
    syncCommDataManager();
    if (signalPanel_)
    {
        signalPanel_->refreshFromGraph();
    }
    if (canvasDialog_ && canvasDialog_->isVisible())
    {
        canvasDialog_->refreshFromGraph();
    }
}

void RobotDeviceLibraryModule::upsertVirtualSignal(const RobotVirtualSignal& signal)
{
    if (!bindingEngine_)
    {
        return;
    }
    RobotSignalGraph graph = bindingEngine_->graph();
    bool replaced = false;
    for (RobotVirtualSignal& existing : graph.virtualSignals)
    {
        if (existing.id == signal.id)
        {
            existing = signal;
            replaced = true;
            break;
        }
    }
    if (!replaced)
    {
        graph.virtualSignals.push_back(signal);
    }
    bindingEngine_->setGraph(graph);
    if (applicationState_)
    {
        applicationState_->signalGraph() = graph;
    }
    syncCommDataManager();
    if (signalPanel_)
    {
        signalPanel_->refreshFromGraph();
    }
    if (canvasDialog_ && canvasDialog_->isVisible())
    {
        canvasDialog_->refreshFromGraph();
    }
}

void RobotDeviceLibraryModule::openSignalCanvas()
{
    if (!canvasDialog_)
    {
        return;
    }
    canvasDialog_->refreshFromGraph();
    canvasDialog_->show();
    canvasDialog_->raise();
    canvasDialog_->activateWindow();
}

void RobotDeviceLibraryModule::onCommSessionEdited(const RobotCommSession& session)
{
    upsertCommSession(session);
    emit commSessionEdited(session);
    notifyDirty();
}

void RobotDeviceLibraryModule::onPhysicalEndpointEdited(const RobotPhysicalEndpoint& endpoint)
{
    upsertCommEndpoint(endpoint);
    emit physicalEndpointEdited(endpoint);
    notifyDirty();
}

void RobotDeviceLibraryModule::onSignalBindingEdited(const RobotSignalBinding& binding)
{
    upsertCommBinding(binding);
    emit signalBindingEdited(binding);
    notifyDirty();
}

void RobotDeviceLibraryModule::onVirtualSignalEdited(const RobotVirtualSignal& signal)
{
    upsertVirtualSignal(signal);
    notifyDirty();
}

void RobotDeviceLibraryModule::setUndoManager(RobotUndoManager* manager)
{
    undoManager_ = manager;
}

void RobotDeviceLibraryModule::configureSimulationService(RobotSimulationService* simulationService)
{
    if (!simulationService)
    {
        return;
    }

    simulationService->setPlayHandler([this]() { onProgramPlayRequested(); });
    simulationService->setPauseHandler([this]() { onProgramPauseRequested(); });
    simulationService->setStopHandler([this]() { onProgramStopRequested(); });
    simulationService->setSpeedHandler([this](double speed) { onProgramPlaybackSpeedChanged(speed); });
}

void RobotDeviceLibraryModule::refreshCommUiFromState()
{
    if (!applicationState_ || !bindingEngine_)
    {
        return;
    }

    bindingEngine_->setGraph(applicationState_->signalGraph());
    bindingEngine_->refreshSubscriptions();
    syncCommDataManager();
    if (signalPanel_)
    {
        signalPanel_->refreshFromGraph();
    }
    if (canvasDialog_ && canvasDialog_->isVisible())
    {
        canvasDialog_->refreshFromGraph();
    }
}

void RobotDeviceLibraryModule::bindUndoBusHandlers()
{
    RobotMessageBus* bus = messageBus();
    if (!bus)
    {
        return;
    }

    bus->subscribe(
        RobotMessageTopics::armTopicAny(RobotMessageTopics::ArmRemoved()),
        [this](const RobotMessageEnvelope& envelope) {
            if (!robotIsUndoRedoSource(envelope.sourceModuleId))
            {
                return;
            }
            RobotArmDeviceRef ref;
            if (envelope.payload.tryGet(ref) && !ref.armId.isEmpty())
            {
                removeArmDeviceLocal(ref.armId);
            }
        });
    bus->subscribe(
        RobotMessageTopics::armTopicAny(RobotMessageTopics::ArmReady()),
        [this](const RobotMessageEnvelope& envelope) {
            if (!robotIsUndoRedoSource(envelope.sourceModuleId))
            {
                return;
            }
            RobotArmMutationSnapshot snapshot;
            if (envelope.payload.tryGet(snapshot))
            {
                restoreArmFromMutationSnapshot(snapshot, envelope.sourceModuleId);
            }
        });
    bus->subscribe(
        RobotMessageTopics::PoseWaypointBatchAdded(),
        [this](const RobotMessageEnvelope& envelope) {
            if (!robotIsUndoRedoSource(envelope.sourceModuleId))
            {
                return;
            }
            RobotPoseWaypointBatch batch;
            if (envelope.payload.tryGet(batch) && armParamsPanel_)
            {
                armParamsPanel_->restorePolishingTrajectory(batch);
            }
        });
    bus->subscribe(
        RobotMessageTopics::PoseWaypointBatchRemoved(),
        [this](const RobotMessageEnvelope& envelope) {
            if (!robotIsUndoRedoSource(envelope.sourceModuleId))
            {
                return;
            }
            RobotPoseWaypointBatch batch;
            if (envelope.payload.tryGet(batch) && armParamsPanel_)
            {
                armParamsPanel_->removePolishingTrajectory(batch);
            }
        });
    bus->subscribe(
        RobotMessageTopics::PoseWaypointAdded(),
        [this](const RobotMessageEnvelope& envelope) {
            if (!robotIsUndoRedoSource(envelope.sourceModuleId))
            {
                return;
            }
            RobotPoseWaypointData data;
            if (envelope.payload.tryGet(data))
            {
                armParamsPanel_->reinstatePoseWaypoint(data);
            }
        });
    bus->subscribe(
        RobotMessageTopics::PoseWaypointRemoved(),
        [this](const RobotMessageEnvelope& envelope) {
            if (!robotIsUndoRedoSource(envelope.sourceModuleId))
            {
                return;
            }
            QString id;
            if (envelope.payload.tryGet(id))
            {
                armParamsPanel_->removePoseWaypointBySceneId(id);
            }
        });
}

RobotArmMutationSnapshot RobotDeviceLibraryModule::buildArmMutationSnapshot(
    const std::shared_ptr<RobotArmDevice>& arm) const
{
    RobotArmMutationSnapshot snapshot;
    if (!arm)
    {
        return snapshot;
    }

    snapshot.armId = arm->id();
    snapshot.armStateJson = arm->toJson();
    if (activeArm_ && activeArm_->id() == arm->id())
    {
        snapshot.programBundleJson =
            RobotDeviceProgramData::armProgramBundleToJson(
                armParamsPanel_->programSet(),
                armParamsPanel_->frameSet());
    }
    else if (dataManager_)
    {
        RobotArmProgramSet programSet;
        RobotArmFrameSet frameSet;
        if (RobotDeviceProgramData::loadArmProgramDataFromDataManager(
                dataManager_,
                arm->id(),
                programSet,
                frameSet,
                nullptr))
        {
            snapshot.programBundleJson =
                RobotDeviceProgramData::armProgramBundleToJson(programSet, frameSet);
        }
    }
    return snapshot;
}

void RobotDeviceLibraryModule::removeArmDeviceLocal(const QString& deviceId)
{
    if (deviceId.isEmpty())
    {
        return;
    }
    deviceRegistry().removeDevice(deviceId);
    if (activeArm_ && activeArm_->id() == deviceId)
    {
        activeArm_.reset();
        armParamsPanel_->clearArm();
    }
    if (dataManager_)
    {
        dataManager_->removeObject(armObjectIdFromDeviceId(deviceId));
    }
    if (applicationState_)
    {
        applicationState_->removeArmData(deviceId);
    }
}

bool RobotDeviceLibraryModule::restoreArmFromMutationSnapshot(
    const RobotArmMutationSnapshot& snapshot,
    const QString& sourceModuleId)
{
    if (!snapshot.isValid())
    {
        return false;
    }

    if (deviceRegistry().armDevice(snapshot.armId))
    {
        publishArmDeviceStateMessage(deviceRegistry().armDevice(snapshot.armId), RobotMessageTopics::ArmReady(), sourceModuleId);
        return true;
    }

    const QString urdfPath = snapshot.armStateJson.value(QStringLiteral("sourcePath")).toString();
    if (urdfPath.isEmpty() || !QFileInfo::exists(urdfPath))
    {
        RV_LOG_ERROR(tr("撤销恢复机械臂失败：URDF 不可用 (%1)").arg(snapshot.armId));
        return false;
    }

    std::shared_ptr<RobotArmDevice> arm;
    QString importError;
    if (!RobotArmImporter::importFromUrdfFile(urdfPath, arm, &importError) || !arm)
    {
        RV_LOG_ERROR(tr("撤销恢复机械臂失败：%1").arg(importError));
        return false;
    }

    arm->setId(snapshot.armId);
    arm->applyStateFromJson(snapshot.armStateJson);
    deviceRegistry().addDevice(arm);
    upsertDeviceObject(arm);
    selectArm(arm);

    if (!snapshot.programBundleJson.isEmpty() && dataManager_)
    {
        RobotArmProgramSet programSet;
        RobotArmFrameSet frameSet;
        QString loadError;
        if (RobotDeviceProgramData::armProgramBundleFromJson(
                snapshot.programBundleJson,
                programSet,
                frameSet,
                &loadError))
        {
            RobotDeviceProgramData::migrateArmProgramBundle(programSet, frameSet, arm->endEffectorPose());
            armParamsPanel_->restoreProgramSet(programSet);
            armParamsPanel_->restoreFrameSet(frameSet);
            syncActiveArmProgramData(programSet, frameSet);
        }
    }

    publishArmDeviceStateMessage(arm, RobotMessageTopics::ArmReady(), sourceModuleId);
    notifyDirty();
    return true;
}

void RobotDeviceLibraryModule::publishArmDeviceStateMessage(
    const std::shared_ptr<RobotArmDevice>& arm,
    const QLatin1String& action,
    const QString& sourceModuleId)
{
    if (!arm || !messageBus())
    {
        return;
    }

    RobotArmDeviceState state;
    state.arm = armRef(arm, false);
    state.frameSet = (activeArm_ && activeArm_->id() == arm->id())
        ? activeFrameSet()
        : RobotArmFrameSet{};
    messageBus()->publish(
        RobotMessageTopics::armTopic(state.arm.armId, action),
        sourceModuleId,
        RobotPropertyPayload::make(RobotPropertyPageIds::ArmBasic, state));
}

RobotPoseWaypointData RobotDeviceLibraryModule::waypointDataForId(const QString& id) const
{
    return armParamsPanel_ ? armParamsPanel_->waypointDataForSceneId(id) : RobotPoseWaypointData{};
}
