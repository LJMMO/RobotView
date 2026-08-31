#include "app/RobotDocument.h"

#include "data/RobotDataManager.h"
#include "data/RobotDataObject.h"
#include "core/RobotTypes.h"
#include "device/RobotArmDevice.h"
#include "simulation/RobotArmFrameKinematics.h"
#include "ui/RobotDataManagerWidget.h"
#include "ui/RobotDeviceLibraryModule.h"
#include "ui/RobotHandEyeModule.h"
#include "ui/RobotModelViewerModule.h"
#include "ui/RobotPointCloudProcessingModule.h"
#include "ui/RobotTpStrategyModule.h"
#include "ui/RobotProgramExportModule.h"
#include "planning/RobotTpStrategyTypes.h"
#include "app/RobotPropertyRouter.h"

#include "ui/RobotSelectionBroker.h"

#include "model/RobotWorldFloorGrid.h"
#include "ui/RobotPropertyPageIds.h"
#include "ui/properties/RobotPropertyPayloadTypes.h"
#include "simulation/RobotArmFrameSet.h"
#include "simulation/RobotMotionInstruction.h"
#include "ui/RobotPropertyPayload.h"

#include <QAction>
#include <QDockWidget>
#include <QHash>
#include <QMainWindow>
#include <QMetaObject>
#include <QSet>
#include <QTabBar>
#include <QTabWidget>
#include <QVariantMap>
#include <QVBoxLayout>
#include <QUuid>

namespace
{
    constexpr int kViewportDockMinimumWidth = 280;

    QSet<QString> pinnedViewerLeftDockTitles()
    {
        return {QObject::tr("属性"), QObject::tr("设备库"), QObject::tr("数据管理器")};
    }

    void registerObject(
        RobotDataManager* manager,
        const QString& id,
        RobotDataSide side,
        RobotDataKind kind,
        const QString& name,
        const QString& parentId,
        const QVariantMap& metadata = {})
    {
        if (!manager)
        {
            return;
        }

        RobotDataObject object;
        object.id = id;
        object.name = name;
        object.side = side;
        object.kind = kind;
        object.parentId = parentId;
        object.metadata = metadata;
        manager->upsertObject(object);
    }

    QString frontendDockObjectId(const QString& dockWidgetObjectName)
    {
        return QStringLiteral("__frontend_dock_%1__").arg(dockWidgetObjectName);
    }
}

RobotDocument::RobotDocument(QObject* parent)
    : QObject(parent)
    , displayName_(tr("未命名工程"))
    , documentId_(QUuid::createUuid().toString(QUuid::WithoutBraces))
{
    containerWidget_ = new QWidget;
    auto* layout = new QVBoxLayout(containerWidget_);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(0);

    window_ = new QMainWindow(containerWidget_);
    window_->setWindowFlags(Qt::Widget);
    window_->setDockNestingEnabled(true);
    window_->setWindowTitle(displayName_);
    layout->addWidget(window_);

    dataManager_ = new RobotDataManager(window_);
    setupModules();
    buildModuleDocks();
    buildLogDock();
    if (deviceLibraryModule_)
    {
        connect(
            deviceLibraryModule_,
            &RobotDeviceLibraryModule::activeArmPresenceChanged,
            this,
            [this](bool hasActiveArm) { setArmPropertiesDockVisible(hasActiveArm); });
    }
    registerFrontendObjects();
    connectViewerLeftDockTabs();
}

void RobotDocument::setDisplayName(const QString& name)
{
    if (displayName_ == name)
    {
        return;
    }
    displayName_ = name;
    if (window_)
    {
        window_->setWindowTitle(name);
    }
    Q_EMIT displayNameChanged(name);
}

void RobotDocument::setDirty(bool dirty)
{
    if (dirty_ == dirty)
    {
        return;
    }
    dirty_ = dirty;
    Q_EMIT dirtyChanged(dirty);
}

void RobotDocument::initialize()
{
    if (handEyeModule_)
    {
        handEyeModule_->initialize();
    }
}

void RobotDocument::activate()
{
    if (modelViewerModule_)
    {
        modelViewerModule_->activate();
    }
    if (handEyeModule_)
    {
        handEyeModule_->activate();
    }
    if (deviceLibraryModule_)
    {
        deviceLibraryModule_->activate();
    }
    if (pointCloudProcessingModule_)
    {
        pointCloudProcessingModule_->activate();
    }
    if (tpStrategyModule_)
    {
        tpStrategyModule_->activate();
    }
    syncTpStrategyPlanningEnvironment();
    updateLeftDockWidths();
    updateRightDockWidths();
}

void RobotDocument::deactivate()
{
    if (modelViewerModule_)
    {
        modelViewerModule_->deactivate();
    }
    if (handEyeModule_)
    {
        handEyeModule_->deactivate();
    }
    if (deviceLibraryModule_)
    {
        deviceLibraryModule_->deactivate();
    }
    if (pointCloudProcessingModule_)
    {
        pointCloudProcessingModule_->deactivate();
    }
    if (tpStrategyModule_)
    {
        tpStrategyModule_->deactivate();
    }
}

void RobotDocument::applyTheme()
{
    if (modelViewerModule_)
    {
        modelViewerModule_->applyThemeToModule();
    }
    if (handEyeModule_)
    {
        handEyeModule_->applyThemeToModule();
    }
    if (deviceLibraryModule_)
    {
        deviceLibraryModule_->applyThemeToModule();
    }
    if (pointCloudProcessingModule_)
    {
        pointCloudProcessingModule_->applyThemeToModule();
    }
    if (tpStrategyModule_)
    {
        tpStrategyModule_->applyThemeToModule();
    }
}

void RobotDocument::applyAppSettings()
{
    if (modelViewerModule_)
    {
        modelViewerModule_->applyAppSettingsToModule();
    }
    if (handEyeModule_)
    {
        handEyeModule_->applyAppSettingsToModule();
    }
    if (deviceLibraryModule_)
    {
        deviceLibraryModule_->applyAppSettingsToModule();
    }
    if (pointCloudProcessingModule_)
    {
        pointCloudProcessingModule_->applyAppSettingsToModule();
    }
    if (tpStrategyModule_)
    {
        tpStrategyModule_->applyAppSettingsToModule();
    }
    if (programExportModule_)
    {
        programExportModule_->applyAppSettingsToModule();
    }
}

void RobotDocument::saveSettings()
{
    if (handEyeModule_)
    {
        handEyeModule_->saveSettings();
    }
}

void RobotDocument::setupModules()
{
    handEyeModule_ = new RobotHandEyeModule(window_);
    modelViewerModule_ = new RobotModelViewerModule(window_);
    deviceLibraryModule_ = new RobotDeviceLibraryModule(window_);
    pointCloudProcessingModule_ = new RobotPointCloudProcessingModule(window_);
    tpStrategyModule_ = new RobotTpStrategyModule(window_);
    programExportModule_ = new RobotProgramExportModule(window_);

    connectModules();

    syncTpStrategyPlanningEnvironment();
    tpStrategyModule_->setPlanningEnvironmentRefresh([this]() {
        syncTpStrategyPlanningEnvironment();
    });

    window_->setCentralWidget(modelViewerModule_->centralWidget());

    modelViewerModule_->setDataManager(dataManager_);
    handEyeModule_->setDataManager(dataManager_);
    deviceLibraryModule_->setDataManager(dataManager_);
    pointCloudProcessingModule_->setDataManager(dataManager_);
    tpStrategyModule_->setDataManager(dataManager_);
    programExportModule_->setDataManager(dataManager_);
    deviceLibraryModule_->setJunExtractPrefix(documentId_);
    modelViewerModule_->setDeviceRegistry(&deviceLibraryModule_->deviceRegistry());

    // 经事件队列标记脏，避免在 OSG/OCCT 导入回调栈里同步 emit dirtyChanged。
    const auto markDirty = [this]() {
        QMetaObject::invokeMethod(
            this,
            [this]() { setDirty(true); },
            Qt::QueuedConnection);
    };
    modelViewerModule_->setDirtyNotifier(markDirty);
    deviceLibraryModule_->setDirtyNotifier(markDirty);
    handEyeModule_->setDirtyNotifier(markDirty);
    pointCloudProcessingModule_->setDirtyNotifier(markDirty);
    tpStrategyModule_->setDirtyNotifier(markDirty);
    programExportModule_->setDirtyNotifier(markDirty);

    junDocument_.setModules(
        {modelViewerModule_, deviceLibraryModule_, handEyeModule_, pointCloudProcessingModule_, tpStrategyModule_});
}

RobotDocument::~RobotDocument()
{
    if (modelViewerModule_)
    {
        modelViewerModule_->setDirtyNotifier({});
    }
    if (deviceLibraryModule_)
    {
        deviceLibraryModule_->setDirtyNotifier({});
        deviceLibraryModule_->cleanupJunExtractDir();
    }
    if (handEyeModule_)
    {
        handEyeModule_->setDirtyNotifier({});
    }
    if (pointCloudProcessingModule_)
    {
        pointCloudProcessingModule_->setDirtyNotifier({});
    }
    if (tpStrategyModule_)
    {
        tpStrategyModule_->setDirtyNotifier({});
    }
}

void RobotDocument::connectPropertyRouter()
{
    if (!modelViewerModule_ || !deviceLibraryModule_)
    {
        return;
    }

    if (!propertyRouter_)
    {
        propertyRouter_ = new RobotPropertyRouter(this);
    }

    propertyRouter_->bind<RobotLogicInstructionData>(
        RobotPropertyPageIds::LogicInstruction,
        [this](const RobotLogicInstructionData& data) {
            deviceLibraryModule_->onLogicInstructionEdited(data.index, data.instruction);
        });
    propertyRouter_->bind<RobotCallInstructionData>(
        RobotPropertyPageIds::CallInstruction,
        [this](const RobotCallInstructionData& data) {
            deviceLibraryModule_->onCallInstructionEdited(data.index, data.instruction);
        });
    propertyRouter_->bind<RobotFrameInstructionData>(
        RobotPropertyPageIds::FrameInstruction,
        [this](const RobotFrameInstructionData& data) {
            deviceLibraryModule_->onFrameInstructionEdited(data.index, data.instruction);
        });
    propertyRouter_->bind<RobotArmFrameEntry>(RobotPropertyPageIds::ArmFrame, [this](const RobotArmFrameEntry& entry) {
        deviceLibraryModule_->onArmFrameEdited(entry);
    });
    propertyRouter_->bind<RobotCommSession>(RobotPropertyPageIds::CommSession, [this](const RobotCommSession& session) {
        deviceLibraryModule_->onCommSessionEdited(session);
    });
    propertyRouter_->bind<RobotPhysicalEndpoint>(
        RobotPropertyPageIds::PhysicalEndpoint,
        [this](const RobotPhysicalEndpoint& endpoint) {
            deviceLibraryModule_->onPhysicalEndpointEdited(endpoint);
        });
    propertyRouter_->bind<RobotSignalBinding>(RobotPropertyPageIds::SignalBinding, [this](const RobotSignalBinding& binding) {
        deviceLibraryModule_->onSignalBindingEdited(binding);
    });
    propertyRouter_->bind<RobotVirtualSignalData>(RobotPropertyPageIds::VirtualSignal, [this](const RobotVirtualSignalData& data) {
        deviceLibraryModule_->onVirtualSignalEdited(data.signal);
    });
    propertyRouter_->bind<RobotWorldFloorGridParams>(
        RobotPropertyPageIds::FloorGrid,
        [this](const RobotWorldFloorGridParams& params) {
            modelViewerModule_->applyWorldFloorGridParams(params);
            setDirty(true);
        });

    connect(
        modelViewerModule_,
        &RobotModelViewerModule::propertyCommitted,
        propertyRouter_,
        &RobotPropertyRouter::dispatchCommitted);

    propertyRouter_->bind<RobotOsgModelInfo>(RobotPropertyPageIds::CadModel, [this](const RobotOsgModelInfo&) {
        setDirty(true);
    });
    propertyRouter_->bind<RobotOsgModelInfo>(RobotPropertyPageIds::PoseWaypoint, [this](const RobotOsgModelInfo&) {
        setDirty(true);
    });
}

void RobotDocument::connectSelectionBroker()
{
    if (!modelViewerModule_)
    {
        return;
    }

    if (!selectionBroker_)
    {
        selectionBroker_ = new RobotSelectionBroker(this);
    }

    connect(
        selectionBroker_,
        &RobotSelectionBroker::selectionRequested,
        this,
        [this](const RobotPropertySelection& selection) {
            if (modelViewerModule_)
            {
                modelViewerModule_->showPropertySelection(selection.payload);
            }
        });
}

void RobotDocument::publishPropertySelection(const QString& sourceModuleId, const RobotPropertyPayload& payload)
{
    if (!selectionBroker_)
    {
        if (modelViewerModule_)
        {
            modelViewerModule_->showPropertySelection(payload);
        }
        return;
    }

    RobotPropertySelection selection;
    selection.payload = payload;
    selection.sourceModuleId = sourceModuleId;
    selectionBroker_->publish(selection);
}

void RobotDocument::connectModules()
{
    connectSelectionBroker();
    modelViewerModule_->setActiveFrameSetProvider([this]() {
        return deviceLibraryModule_ ? deviceLibraryModule_->activeFrameSet()
                                    : RobotArmFrameSet::createDefault();
    });
    modelViewerModule_->setEmbeddedImagePreview(handEyeModule_->imagePreviewWidget());
    connect(
        handEyeModule_,
        &RobotHandEyeModule::imagePreviewAvailableChanged,
        modelViewerModule_,
        &RobotModelViewerModule::setImagePreviewAvailable);
    // 默认 YOLO 样图在模块构造时已就绪，信号会早于 connect 发出；接线后补一次当前状态。
    modelViewerModule_->setImagePreviewAvailable(handEyeModule_->isImagePreviewAvailable());
    connect(
        handEyeModule_,
        &RobotHandEyeModule::yoloPointCloudModelReady,
        modelViewerModule_,
        &RobotModelViewerModule::displayPointCloudModel);
    connect(
        pointCloudProcessingModule_,
        &RobotPointCloudProcessingModule::processedCloudReady,
        modelViewerModule_,
        &RobotModelViewerModule::displayPointCloudModel);
    connect(
        deviceLibraryModule_,
        &RobotDeviceLibraryModule::armDeviceReady,
        modelViewerModule_,
        &RobotModelViewerModule::displayArmDevice);
    connect(
        deviceLibraryModule_,
        &RobotDeviceLibraryModule::armDeviceReady,
        this,
        [this](const std::shared_ptr<RobotArmDevice>& arm) {
            if (!modelViewerModule_ || !deviceLibraryModule_ || !arm)
            {
                return;
            }
            modelViewerModule_->showPropertySelection(
                RobotPropertyPayload::make(RobotPropertyPageIds::ArmBasic, arm));
            const RobotArmFrameSet frameSet = deviceLibraryModule_->activeFrameSet();
            modelViewerModule_->syncArmFrameAxes(arm->id(), arm, frameSet);
            RobotArmBasicEndEffectorUpdate update;
            update.poseMeters = RobotArmFrameKinematics::activeToolTcpInBase(arm->endEffectorPose(), frameSet);
            modelViewerModule_->updatePropertySelection(
                RobotPropertyPayload::make(RobotPropertyPageIds::ArmBasic, update));
        });
    connect(
        deviceLibraryModule_,
        &RobotDeviceLibraryModule::armDeviceUpdated,
        this,
        [this](const std::shared_ptr<RobotArmDevice>& arm) {
            if (!modelViewerModule_ || !arm)
            {
                return;
            }
            modelViewerModule_->updateArmDevice(arm);
            if (deviceLibraryModule_)
            {
                const RobotArmFrameSet frameSet = deviceLibraryModule_->activeFrameSet();
                RobotArmBasicEndEffectorUpdate update;
                update.poseMeters = RobotArmFrameKinematics::activeToolTcpInBase(arm->endEffectorPose(), frameSet);
                modelViewerModule_->updatePropertySelection(
                    RobotPropertyPayload::make(RobotPropertyPageIds::ArmBasic, update));
                modelViewerModule_->syncArmFrameAxes(arm->id(), arm, frameSet);
            }
        });
    connect(
        deviceLibraryModule_,
        &RobotDeviceLibraryModule::armSimulationPoseUpdated,
        this,
        [this](const std::shared_ptr<RobotArmDevice>& arm) {
            if (!modelViewerModule_ || !deviceLibraryModule_ || !arm)
            {
                return;
            }
            modelViewerModule_->updateArmSimulationPose(arm, deviceLibraryModule_->activeFrameSet());
        });
    connect(
        deviceLibraryModule_,
        &RobotDeviceLibraryModule::armDeviceRemoved,
        modelViewerModule_,
        &RobotModelViewerModule::removeArmDevice);
    connect(
        deviceLibraryModule_,
        &RobotDeviceLibraryModule::poseWaypointAdded,
        modelViewerModule_,
        &RobotModelViewerModule::displayPoseWaypoint);
    connect(
        deviceLibraryModule_,
        &RobotDeviceLibraryModule::poseWaypointRemoved,
        modelViewerModule_,
        &RobotModelViewerModule::removePoseWaypoint);
    connect(
        modelViewerModule_,
        &RobotModelViewerModule::poseWaypointTransformed,
        deviceLibraryModule_,
        &RobotDeviceLibraryModule::onPoseWaypointTransformed);
    connect(
        modelViewerModule_,
        &RobotModelViewerModule::poseWaypointSelected,
        deviceLibraryModule_,
        &RobotDeviceLibraryModule::onPoseWaypointSelected);
    connect(
        modelViewerModule_,
        &RobotModelViewerModule::viewportSelectionCleared,
        deviceLibraryModule_,
        &RobotDeviceLibraryModule::clearInstructionSelection);
    connect(
        deviceLibraryModule_,
        &RobotDeviceLibraryModule::instructionSelectionCleared,
        modelViewerModule_,
        &RobotModelViewerModule::onInstructionSelectionCleared);
    connect(
        modelViewerModule_,
        &RobotModelViewerModule::armJointsEdited,
        deviceLibraryModule_,
        &RobotDeviceLibraryModule::onArmJointsEdited);
    connect(
        deviceLibraryModule_,
        &RobotDeviceLibraryModule::poseWaypointActivateRequested,
        modelViewerModule_,
        &RobotModelViewerModule::selectPoseWaypoint);
    connect(
        deviceLibraryModule_,
        &RobotDeviceLibraryModule::logicInstructionActivateRequested,
        this,
        [this](int index, const RobotMotionInstruction& instruction) {
            RobotLogicInstructionData data;
            data.index = index;
            data.instruction = instruction;
            publishPropertySelection(
                deviceLibraryModule_->moduleId(),
                RobotPropertyPayload::make(RobotPropertyPageIds::LogicInstruction, data));
        });
    connect(
        deviceLibraryModule_,
        &RobotDeviceLibraryModule::callInstructionActivateRequested,
        this,
        [this](int index,
               const RobotMotionInstruction& instruction,
               const QStringList& programIds,
               const QStringList& programNames) {
            RobotCallInstructionData data;
            data.index = index;
            data.instruction = instruction;
            data.programIds = programIds;
            data.programNames = programNames;
            publishPropertySelection(
                deviceLibraryModule_->moduleId(),
                RobotPropertyPayload::make(RobotPropertyPageIds::CallInstruction, data));
        });
    connect(
        deviceLibraryModule_,
        &RobotDeviceLibraryModule::frameInstructionActivateRequested,
        this,
        [this](int index, const RobotMotionInstruction& instruction, const RobotArmFrameSet& frameSet) {
            RobotFrameInstructionData data;
            data.index = index;
            data.instruction = instruction;
            data.frameSet = frameSet;
            publishPropertySelection(
                deviceLibraryModule_->moduleId(),
                RobotPropertyPayload::make(RobotPropertyPageIds::FrameInstruction, data));
        });
    connect(
        deviceLibraryModule_,
        &RobotDeviceLibraryModule::armFrameActivateRequested,
        this,
        [this](const RobotArmFrameEntry& entry) {
            publishPropertySelection(
                deviceLibraryModule_->moduleId(),
                RobotPropertyPayload::make(RobotPropertyPageIds::ArmFrame, entry));
        });
    connect(
        deviceLibraryModule_,
        &RobotDeviceLibraryModule::armFrameSetChanged,
        this,
        [this](const QString& armId, const RobotArmFrameSet& frameSet) {
            if (!modelViewerModule_ || !deviceLibraryModule_)
            {
                return;
            }
            const std::shared_ptr<RobotArmDevice> arm = deviceLibraryModule_->activeArm();
            modelViewerModule_->syncArmFrameAxes(armId, arm, frameSet);
            if (arm && arm->id() == armId)
            {
                modelViewerModule_->updateArmDevice(arm);
                RobotArmBasicEndEffectorUpdate update;
                update.poseMeters = RobotArmFrameKinematics::activeToolTcpInBase(arm->endEffectorPose(), frameSet);
                modelViewerModule_->updatePropertySelection(
                    RobotPropertyPayload::make(RobotPropertyPageIds::ArmBasic, update));
            }
        });
    connect(
        deviceLibraryModule_,
        &RobotDeviceLibraryModule::commSessionActivateRequested,
        this,
        [this](const RobotCommSession& session) {
            publishPropertySelection(
                deviceLibraryModule_->moduleId(),
                RobotPropertyPayload::make(RobotPropertyPageIds::CommSession, session));
        });
    connect(
        deviceLibraryModule_,
        &RobotDeviceLibraryModule::physicalEndpointActivateRequested,
        this,
        [this](const RobotPhysicalEndpoint& endpoint,
               const QStringList& sessionNames,
               const QStringList& sessionIds) {
            RobotPhysicalEndpointData data;
            data.endpoint = endpoint;
            data.sessionNames = sessionNames;
            data.sessionIds = sessionIds;
            publishPropertySelection(
                deviceLibraryModule_->moduleId(),
                RobotPropertyPayload::make(RobotPropertyPageIds::PhysicalEndpoint, data));
        });
    connect(
        deviceLibraryModule_,
        &RobotDeviceLibraryModule::signalBindingActivateRequested,
        this,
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
            publishPropertySelection(
                deviceLibraryModule_->moduleId(),
                RobotPropertyPayload::make(RobotPropertyPageIds::SignalBinding, data));
        });
    connect(
        deviceLibraryModule_,
        &RobotDeviceLibraryModule::virtualSignalActivateRequested,
        this,
        [this](const RobotVirtualSignal& signal) {
            RobotVirtualSignalData data;
            data.signal = signal;
            if (deviceLibraryModule_)
            {
                deviceLibraryModule_->armCatalog(&data.armIds, &data.armNames);
            }
            publishPropertySelection(
                deviceLibraryModule_->moduleId(),
                RobotPropertyPayload::make(RobotPropertyPageIds::VirtualSignal, data));
        });
    connectPropertyRouter();
    connect(
        modelViewerModule_,
        &RobotModelViewerModule::programPlayRequested,
        deviceLibraryModule_,
        &RobotDeviceLibraryModule::onProgramPlayRequested);
    connect(
        modelViewerModule_,
        &RobotModelViewerModule::programPauseRequested,
        deviceLibraryModule_,
        &RobotDeviceLibraryModule::onProgramPauseRequested);
    connect(
        modelViewerModule_,
        &RobotModelViewerModule::programStopRequested,
        deviceLibraryModule_,
        &RobotDeviceLibraryModule::onProgramStopRequested);
    connect(
        modelViewerModule_,
        &RobotModelViewerModule::programPlaybackSpeedChanged,
        deviceLibraryModule_,
        &RobotDeviceLibraryModule::onProgramPlaybackSpeedChanged);
    connect(
        deviceLibraryModule_,
        &RobotDeviceLibraryModule::programTrajectoryRecordingChanged,
        modelViewerModule_,
        &RobotModelViewerModule::setProgramTrajectoryRecording);
    connect(
        deviceLibraryModule_,
        &RobotDeviceLibraryModule::programTrajectoryCleared,
        modelViewerModule_,
        &RobotModelViewerModule::clearProgramTrajectory);
    connect(
        deviceLibraryModule_,
        &RobotDeviceLibraryModule::exportProgramRequested,
        this,
        [this]() {
            if (!deviceLibraryModule_ || !programExportModule_)
            {
                return;
            }
            const std::shared_ptr<RobotArmDevice> arm = deviceLibraryModule_->activeArm();
            if (!arm)
            {
                return;
            }
            programExportModule_->setExportContext(
                arm->id(),
                arm->name(),
                deviceLibraryModule_->activeProgramSet(),
                deviceLibraryModule_->activeFrameSet(),
                arm);
            programExportModule_->showExportDialog(window_);
        });
    if (RobotDataManagerWidget* dataManagerWidget = modelViewerModule_->dataManagerWidget())
    {
        connect(
            dataManagerWidget,
            &RobotDataManagerWidget::deviceObjectActivated,
            deviceLibraryModule_,
            &RobotDeviceLibraryModule::onDataManagerDeviceActivated);
        connect(
            dataManagerWidget,
            &RobotDataManagerWidget::deviceObjectDeleteRequested,
            deviceLibraryModule_,
            &RobotDeviceLibraryModule::onDataManagerDeviceDeleteRequested);
        connect(
            dataManagerWidget,
            &RobotDataManagerWidget::dockVisibilityToggleRequested,
            this,
            &RobotDocument::onDockVisibilityToggleRequested);
    }
    connect(
        handEyeModule_,
        &RobotHandEyeModule::yoloPointCloudClearRequested,
        modelViewerModule_,
        &RobotModelViewerModule::clearPointCloudModels);
    connect(
        tpStrategyModule_,
        &RobotTpStrategyModule::appendPolishingTrajectoryRequested,
        this,
        [this](
            const std::vector<Pose6d>& approachMeters,
            const std::vector<Pose6d>& machiningMeters,
            const std::vector<Pose6d>& retractMeters) {
            if (!deviceLibraryModule_)
            {
                return;
            }
            QString errorMessage;
            deviceLibraryModule_->appendPolishingTrajectory(
                approachMeters,
                machiningMeters,
                retractMeters,
                &errorMessage);
        });
    connect(
        tpStrategyModule_,
        &RobotTpStrategyModule::previewPathRequested,
        modelViewerModule_,
        &RobotModelViewerModule::setPolishingPathPreview);
    connect(
        tpStrategyModule_,
        &RobotTpStrategyModule::cadFeaturePickRequested,
        this,
        [this](int pickKind, bool continuous) {
            if (modelViewerModule_)
            {
                modelViewerModule_->setCadFeaturePickMode(pickKind, QString(), continuous);
            }
        });
    connect(
        tpStrategyModule_,
        &RobotTpStrategyModule::cadFeaturePickStopRequested,
        this,
        [this]() {
            if (modelViewerModule_)
            {
				modelViewerModule_->setCadFeaturePickMode(0, QString());
			}
		});
	connect(
		modelViewerModule_,
		&RobotModelViewerModule::cadFeatureEdgePicked,
		tpStrategyModule_,
		&RobotTpStrategyModule::onCadFeatureEdgePicked);
	connect(
		modelViewerModule_,
		&RobotModelViewerModule::cadFeatureFacePicked,
		tpStrategyModule_,
		&RobotTpStrategyModule::onCadFeatureFacePicked);
}

void RobotDocument::syncTpStrategyPlanningEnvironment()
{
    if (!tpStrategyModule_ || !modelViewerModule_)
    {
        return;
    }

    modelViewerModule_->syncSceneModelsToBackend();

    RobotTpStrategyEnvironment environment;
    environment.solidStore = &modelViewerModule_->occtWorkspace().solidStore();
    environment.dataManager = dataManager_;

    if (deviceLibraryModule_ && deviceLibraryModule_->activeArm())
    {
        environment.hasActiveArm = true;
        environment.worldToRobotBase = deviceLibraryModule_->activeArm()->baseTransformInWorld().inverse();
    }

    tpStrategyModule_->setPlanningEnvironment(environment);
}

void RobotDocument::buildModuleDocks()
{
    QHash<QString, QDockWidget*> tabGroups;

    const QList<RobotWorkspaceModule*> dockModules = {
        handEyeModule_,
        modelViewerModule_,
        deviceLibraryModule_,
        pointCloudProcessingModule_,
        tpStrategyModule_,
        programExportModule_};
    for (RobotWorkspaceModule* module : dockModules)
    {
        const QList<RobotWorkspaceModule::DockSpec> specs = module->docks();
        for (const RobotWorkspaceModule::DockSpec& spec : specs)
        {
            if (!spec.widget)
            {
                continue;
            }

            auto* dock = new QDockWidget(spec.title, window_);
            dock->setObjectName(QStringLiteral("Dock_%1_%2").arg(module->moduleId()).arg(spec.title));
            dock->setFeatures(QDockWidget::NoDockWidgetFeatures);
            dock->setWidget(spec.widget);
            const int minWidth = spec.preferredWidth > 0 ? spec.preferredWidth : kViewportDockMinimumWidth;
            dock->setMinimumWidth(minWidth);
            dock->setMaximumWidth(QWIDGETSIZE_MAX);
            window_->addDockWidget(spec.area, dock);

            if (!spec.tabGroup.isEmpty())
            {
                if (QDockWidget* existing = tabGroups.value(spec.tabGroup, nullptr))
                {
                    window_->tabifyDockWidget(existing, dock);
                    window_->setTabPosition(spec.area, QTabWidget::South);
                }
                else
                {
                    tabGroups.insert(spec.tabGroup, dock);
                }
            }

            ModuleDock entry;
            entry.dock = dock;
            entry.preferredWidth = spec.preferredWidth;
            entry.area = spec.area;
            entry.tabGroup = spec.tabGroup;
            moduleDocks_.push_back(entry);

            if (module->moduleId() == QStringLiteral("devicelibrary") &&
                spec.title == tr("机械臂属性"))
            {
                armPropertiesDock_ = dock;
                dock->setVisible(false);
            }
        }
    }

    window_->setCorner(Qt::BottomLeftCorner, Qt::LeftDockWidgetArea);
    window_->setCorner(Qt::BottomRightCorner, Qt::RightDockWidgetArea);

    applyViewerLeftDockDefaults();
}

void RobotDocument::setArmPropertiesDockVisible(bool visible)
{
    if (!armPropertiesDock_)
    {
        return;
    }
    armPropertiesDock_->setVisible(visible);
    if (visible)
    {
        armPropertiesDock_->raise();
        updateLeftDockWidths();
    }
}

void RobotDocument::buildLogDock()
{
    if (!window_ || logDock_)
    {
        return;
    }

    // 底部 dock + 左右角归左右区：运行信息只出现在中间视口正下方，不横跨整窗。
    logDock_ = new QDockWidget(tr("运行信息"), window_);
    logDock_->setObjectName(QStringLiteral("LogDock"));
    logDock_->setFeatures(QDockWidget::NoDockWidgetFeatures);
    logDock_->setMinimumHeight(140);
    logDock_->setVisible(true);
    window_->addDockWidget(Qt::BottomDockWidgetArea, logDock_);
    window_->resizeDocks({logDock_}, {180}, Qt::Vertical);
}

void RobotDocument::attachSharedLogPanel(QWidget* panel)
{
    if (!logDock_ || !panel)
    {
        return;
    }

    if (logDock_->widget() == panel)
    {
        logDock_->setVisible(true);
        return;
    }

    logDock_->setWidget(panel);
    logDock_->setVisible(true);
    if (window_)
    {
        window_->resizeDocks({logDock_}, {180}, Qt::Vertical);
    }
}

void RobotDocument::detachSharedLogPanel()
{
    if (!logDock_ || !logDock_->widget())
    {
        return;
    }
    logDock_->setWidget(nullptr);
}

void RobotDocument::applyViewerLeftDockDefaults()
{
    const QSet<QString> pinnedTitles = pinnedViewerLeftDockTitles();

    QDockWidget* primaryDock = nullptr;
    for (const ModuleDock& entry : moduleDocks_)
    {
        if (entry.tabGroup != QStringLiteral("viewerLeft") || !entry.dock)
        {
            continue;
        }

        const QString title = entry.dock->windowTitle();
        if (pinnedTitles.contains(title))
        {
            entry.dock->setVisible(true);
            if (title == tr("属性"))
            {
                primaryDock = entry.dock;
            }
        }
        else
        {
            entry.dock->setVisible(false);
        }
    }

    if (primaryDock)
    {
        primaryDock->raise();
    }
    updateLeftDockWidths();
}

QVector<QDockWidget*> RobotDocument::viewerLeftDocks() const
{
    QVector<QDockWidget*> docks;
    for (const ModuleDock& entry : moduleDocks_)
    {
        if (entry.tabGroup == QStringLiteral("viewerLeft") && entry.dock)
        {
            docks.push_back(entry.dock);
        }
    }
    return docks;
}

QTabBar* RobotDocument::findViewerLeftTabBar() const
{
    if (!window_)
    {
        return nullptr;
    }

    QSet<QString> leftTitles;
    for (QDockWidget* dock : viewerLeftDocks())
    {
        leftTitles.insert(dock->windowTitle());
    }
    if (leftTitles.isEmpty())
    {
        return nullptr;
    }

    for (QTabBar* tabBar : window_->findChildren<QTabBar*>())
    {
        for (int tabIndex = 0; tabIndex < tabBar->count(); ++tabIndex)
        {
            if (leftTitles.contains(tabBar->tabText(tabIndex)))
            {
                return tabBar;
            }
        }
    }
    return nullptr;
}

void RobotDocument::connectViewerLeftDockTabs()
{
    if (!window_)
    {
        return;
    }

    QTabBar* tabBar = findViewerLeftTabBar();
    if (!tabBar)
    {
        return;
    }

    connect(tabBar, &QTabBar::currentChanged, this, [this, tabBar](int index) {
        onViewerLeftDockTabChanged(tabBar, index);
    });

    onViewerLeftDockTabChanged(tabBar, tabBar->currentIndex());
}

void RobotDocument::onDockVisibilityToggleRequested(const QString& objectId)
{
    if (!dataManager_ || objectId.isEmpty())
    {
        return;
    }

    const RobotDataObject object = dataManager_->objectById(objectId);
    if (object.kind != RobotDataKind::Dock ||
        object.metadata.value(RobotDataMetadataKey::dockPinned(), false).toBool())
    {
        return;
    }

    const QString dockWidgetObjectName =
        object.metadata.value(RobotDataMetadataKey::dockWidgetObjectName()).toString();
    QDockWidget* dock = dockWidgetObjectName.isEmpty()
        ? nullptr
        : window_->findChild<QDockWidget*>(dockWidgetObjectName);
    if (!dock)
    {
        return;
    }

    const bool visible = !dock->isVisible();
    dock->setVisible(visible);
    if (visible)
    {
        dock->raise();
    }

    RobotDataObject updated = object;
    updated.metadata.insert(RobotDataMetadataKey::dockVisible(), visible);
    dataManager_->upsertObject(updated);

    updateLeftDockWidths();
    if (QTabBar* tabBar = findViewerLeftTabBar())
    {
        onViewerLeftDockTabChanged(tabBar, tabBar->currentIndex());
    }
}

void RobotDocument::onViewerLeftDockTabChanged(QTabBar* tabBar, int index)
{
    if (!tabBar || index < 0 || index >= tabBar->count())
    {
        return;
    }

    const QString currentTabTitle = tabBar->tabText(index);
    const bool tpStrategyDockActive = currentTabTitle == tr("创建打磨轨迹");

    if (handEyeModule_)
    {
        handEyeModule_->setCalibrationDockActive(currentTabTitle == tr("手眼标定"));
        handEyeModule_->setYoloDockActive(currentTabTitle == tr("YOLO 分割"));
    }

    if (!tpStrategyDockActive && tpStrategyModule_)
    {
        tpStrategyModule_->stopFeatureSelection();
    }
}

void RobotDocument::registerFrontendObjects()
{
    if (!dataManager_)
    {
        return;
    }

    const QString pagesId = QStringLiteral("__frontend_pages__");
    if (dataManager_->contains(pagesId))
    {
        dataManager_->removeObject(pagesId);
    }

    const QString docksId = QStringLiteral("__frontend_docks__");
    registerObject(
        dataManager_,
        docksId,
        RobotDataSide::Frontend,
        RobotDataKind::Collection,
        tr("停靠面板"),
        RobotDataManager::frontendRootObjectId());

    const QSet<QString> pinnedTitles = pinnedViewerLeftDockTitles();
    QSet<QString> activeDockIds;
    activeDockIds.insert(docksId);

    int dockOrder = 0;
    for (const ModuleDock& entry : moduleDocks_)
    {
        if (!entry.dock || entry.tabGroup != QStringLiteral("viewerLeft"))
        {
            continue;
        }

        const QString dockWidgetObjectName = entry.dock->objectName();
        const QString dockId = frontendDockObjectId(dockWidgetObjectName);
        const QString title = entry.dock->windowTitle();

        QVariantMap metadata;
        metadata.insert(RobotDataMetadataKey::order(), dockOrder++);
        metadata.insert(RobotDataMetadataKey::dockVisible(), entry.dock->isVisible());
        metadata.insert(RobotDataMetadataKey::dockPinned(), pinnedTitles.contains(title));
        metadata.insert(RobotDataMetadataKey::dockWidgetObjectName(), dockWidgetObjectName);

        registerObject(
            dataManager_,
            dockId,
            RobotDataSide::Frontend,
            RobotDataKind::Dock,
            title,
            docksId,
            metadata);
        activeDockIds.insert(dockId);
    }

    const QList<RobotDataObject> dockChildren = dataManager_->childObjects(docksId);
    for (const RobotDataObject& child : dockChildren)
    {
        if (!activeDockIds.contains(child.id))
        {
            dataManager_->removeObject(child.id);
        }
    }
}

void RobotDocument::updateLeftDockWidths()
{
    if (!window_)
    {
        return;
    }

    QDockWidget* primaryLeftDock = nullptr;
    int primaryWidth = 320;

    for (const ModuleDock& entry : moduleDocks_)
    {
        if (!entry.dock || !entry.dock->isVisible() || entry.area != Qt::LeftDockWidgetArea)
        {
            continue;
        }

        const int minWidth = entry.preferredWidth > 0 ? entry.preferredWidth : kViewportDockMinimumWidth;
        entry.dock->setMinimumWidth(minWidth);
        entry.dock->setMaximumWidth(QWIDGETSIZE_MAX);

        if (!primaryLeftDock)
        {
            primaryLeftDock = entry.dock;
            primaryWidth = entry.preferredWidth;
        }
    }

    if (primaryLeftDock)
    {
        window_->resizeDocks({primaryLeftDock}, {primaryWidth}, Qt::Horizontal);
    }
}

void RobotDocument::updateRightDockWidths()
{
    if (!window_)
    {
        return;
    }

    QDockWidget* primaryRightDock = nullptr;
    int primaryWidth = 360;

    for (const ModuleDock& entry : moduleDocks_)
    {
        if (!entry.dock || !entry.dock->isVisible() || entry.area != Qt::RightDockWidgetArea)
        {
            continue;
        }

        const int minWidth = entry.preferredWidth > 0 ? entry.preferredWidth : kViewportDockMinimumWidth;
        entry.dock->setMinimumWidth(minWidth);
        entry.dock->setMaximumWidth(QWIDGETSIZE_MAX);

        if (!primaryRightDock)
        {
            primaryRightDock = entry.dock;
            primaryWidth = entry.preferredWidth > 0 ? entry.preferredWidth : 360;
        }
    }

    if (primaryRightDock)
    {
        window_->resizeDocks({primaryRightDock}, {primaryWidth}, Qt::Horizontal);
    }
}
