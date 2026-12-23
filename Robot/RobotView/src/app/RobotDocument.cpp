#include "app/RobotDocument.h"
#include "app/RobotAppSettings.h"

#include "app/RobotDocumentContext.h"
#include "app/RobotMessageStationBundle.h"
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
#include "model/RobotPointCloudModel.h"

#include "msg/RobotMessageBus.h"
#include "msg/RobotUndoManager.h"

#include "events/RobotCommandEvents.h"
#include "events/RobotProgramEvents.h"
#include "events/RobotDataEvents.h"

#include "io/RobotAppLogger.h"
#include "io/RobotJunProject.h"
#include "ui/RobotWorkspaceModule.h"
#include "RobotApplicationState.h"
#include "ui/RobotPropertyPageIds.h"
#include "ui/properties/RobotPropertyPayloadTypes.h"
#include "simulation/RobotArmFrameSet.h"
#include "simulation/RobotMotionInstruction.h"
#include "msg/RobotPropertyPayload.h"

#include <algorithm>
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

    bool moduleHasCapability(
        WorkspaceModuleCapability entryCapabilities,
        WorkspaceModuleCapability required)
    {
        return (static_cast<quint32>(entryCapabilities) & static_cast<quint32>(required)) != 0;
    }

    WorkspaceModuleCapability moduleCapabilities(
        WorkspaceModuleCapability first,
        WorkspaceModuleCapability second)
    {
        return static_cast<WorkspaceModuleCapability>(
            static_cast<quint32>(first) | static_cast<quint32>(second));
    }

    template<typename... Capabilities>
    WorkspaceModuleCapability combineCapabilities(Capabilities... capabilities)
    {
        quint32 combined = 0;
        ((combined |= static_cast<quint32>(capabilities)), ...);
        return static_cast<WorkspaceModuleCapability>(combined);
    }

    bool entryOrderedBefore(const WorkspaceModuleEntry& left, const WorkspaceModuleEntry& right, bool byProjectIo)
    {
        return byProjectIo ? left.projectIoOrder < right.projectIoOrder
                           : left.dockBuildOrder < right.dockBuildOrder;
    }

    QSet<QString> pinnedViewerLeftDockTitles()
    {
        const QStringList titles = RobotAppSettings::instance().alwaysVisibleDockTitles();
        return QSet<QString>(titles.begin(), titles.end());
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
    messageBus_ = new RobotMessageBus(window_);
    undoManager_ = new RobotUndoManager(window_);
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

void RobotDocument::forEachModule(
    WorkspaceModuleCapability required,
    const std::function<void(RobotWorkspaceModule&)>& fn) const
{
    for (const WorkspaceModuleEntry& entry : workspaceModules_)
    {
        if (entry.module && moduleHasCapability(entry.capabilities, required))
        {
            fn(*entry.module);
        }
    }
}

void RobotDocument::forEachModuleReverse(
    WorkspaceModuleCapability required,
    const std::function<void(RobotWorkspaceModule&)>& fn) const
{
    for (int index = workspaceModules_.size() - 1; index >= 0; --index)
    {
        const WorkspaceModuleEntry& entry = workspaceModules_.at(index);
        if (entry.module && moduleHasCapability(entry.capabilities, required))
        {
            fn(*entry.module);
        }
    }
}

void RobotDocument::forEachModuleOrdered(
    WorkspaceModuleCapability required,
    bool reverse,
    const std::function<void(RobotWorkspaceModule&)>& fn) const
{
    QVector<WorkspaceModuleEntry> ordered = workspaceModules_;
    std::stable_sort(
        ordered.begin(),
        ordered.end(),
        [](const WorkspaceModuleEntry& left, const WorkspaceModuleEntry& right) {
            return left.projectIoOrder < right.projectIoOrder;
        });

    if (reverse)
    {
        for (int index = ordered.size() - 1; index >= 0; --index)
        {
            const WorkspaceModuleEntry& entry = ordered.at(index);
            if (entry.module && moduleHasCapability(entry.capabilities, required))
            {
                fn(*entry.module);
            }
        }
        return;
    }

    for (const WorkspaceModuleEntry& entry : ordered)
    {
        if (entry.module && moduleHasCapability(entry.capabilities, required))
        {
            fn(*entry.module);
        }
    }
}

void RobotDocument::forEachDockBuildEntry(const std::function<void(const WorkspaceModuleEntry&)>& fn) const
{
    QVector<WorkspaceModuleEntry> ordered = workspaceModules_;
    std::stable_sort(
        ordered.begin(),
        ordered.end(),
        [](const WorkspaceModuleEntry& left, const WorkspaceModuleEntry& right) {
            return left.dockBuildOrder < right.dockBuildOrder;
        });
    for (const WorkspaceModuleEntry& entry : ordered)
    {
        fn(entry);
    }
}

void RobotDocument::initialize()
{
    forEachModule(WorkspaceModuleCapability::PersistsSettings, [](RobotWorkspaceModule& module) {
        module.initializeModule();
    });
}

void RobotDocument::activate()
{
    forEachModule(WorkspaceModuleCapability::Lifecycle, [](RobotWorkspaceModule& module) {
        module.activate();
    });
    syncTpStrategyPlanningEnvironment();
    updateLeftDockWidths();
    updateRightDockWidths();
}

void RobotDocument::deactivate()
{
    forEachModule(WorkspaceModuleCapability::Lifecycle, [](RobotWorkspaceModule& module) {
        module.deactivate();
    });
}

void RobotDocument::applyTheme()
{
    forEachModule(WorkspaceModuleCapability::Lifecycle, [](RobotWorkspaceModule& module) {
        module.applyThemeToModule();
    });
}

void RobotDocument::applyAppSettings()
{
    forEachModule(WorkspaceModuleCapability::Lifecycle, [](RobotWorkspaceModule& module) {
        module.applyAppSettingsToModule();
    });
}

QStringList RobotDocument::viewerLeftDockTitles() const
{
    QStringList titles;
    for (const ModuleDock& entry : moduleDocks_)
    {
        if (entry.tabGroup != QStringLiteral("viewerLeft") || !entry.dock)
        {
            continue;
        }
        titles.push_back(entry.dock->windowTitle());
    }
    return titles;
}

void RobotDocument::applyAlwaysVisibleInterfaces()
{
    applyViewerLeftDockDefaults();
    if (!dataManager_)
    {
        return;
    }

    const QSet<QString> pinnedTitles = pinnedViewerLeftDockTitles();
    for (const ModuleDock& entry : moduleDocks_)
    {
        if (entry.tabGroup != QStringLiteral("viewerLeft") || !entry.dock)
        {
            continue;
        }

        const QString dockId = frontendDockObjectId(entry.dock->objectName());
        RobotDataObject object = dataManager_->objectById(dockId);
        if (!object.isValid())
        {
            continue;
        }

        object.metadata.insert(
            RobotDataMetadataKey::dockPinned(),
            pinnedTitles.contains(entry.dock->windowTitle()));
        object.metadata.insert(RobotDataMetadataKey::dockVisible(), entry.dock->isVisible());
        dataManager_->upsertObject(object);
    }

    updateLeftDockWidths();
    if (QTabBar* tabBar = findViewerLeftTabBar())
    {
        onViewerLeftDockTabChanged(tabBar, tabBar->currentIndex());
    }
}

void RobotDocument::saveSettings()
{
    forEachModule(WorkspaceModuleCapability::PersistsSettings, [](RobotWorkspaceModule& module) {
        module.saveModuleSettings();
    });
}

QString RobotDocument::activeArmId() const
{
    return deviceLibraryModule_ && deviceLibraryModule_->activeArm()
        ? deviceLibraryModule_->activeArm()->id()
        : QString();
}

void RobotDocument::setupModules()
{
    registerWorkspaceModuleDescriptors();
    createWorkspaceModules();

    if (!applicationState_)
    {
        applicationState_ = std::make_unique<RobotApplicationState>();
    }

    wireCommonModules();
    wireModuleSpecific();
    connectModules();

    for (const WorkspaceModuleEntry& entry : workspaceModules_)
    {
        if (entry.module && moduleHasCapability(entry.capabilities, WorkspaceModuleCapability::ProvidesCentral))
        {
            window_->setCentralWidget(entry.module->centralWidget());
            break;
        }
    }

    syncTpStrategyPlanningEnvironment();

    stationBundle_ = std::make_unique<RobotMessageStationBundle>();
    RobotDocumentContext context(*this);
    wireDocumentStation(context, *stationBundle_);

    projectPreResetHook_ = [this]() {
        if (undoManager_)
        {
            undoManager_->clear();
        }
    };
}

void RobotDocument::registerWorkspaceModuleDescriptors()
{
    workspaceModules_.clear();

    const WorkspaceModuleCapability lifecycleAndProjectIo = combineCapabilities(
        WorkspaceModuleCapability::Lifecycle,
        WorkspaceModuleCapability::ProjectIO,
        WorkspaceModuleCapability::NeedsDataManager,
        WorkspaceModuleCapability::NeedsMessageBus);

    const WorkspaceModuleCapability modelViewerCaps = combineCapabilities(
        lifecycleAndProjectIo,
        WorkspaceModuleCapability::NeedsUndo,
        WorkspaceModuleCapability::ProvidesCentral);

    const WorkspaceModuleCapability deviceLibraryCaps = combineCapabilities(
        lifecycleAndProjectIo,
        WorkspaceModuleCapability::NeedsUndo);

    const WorkspaceModuleCapability handEyeCaps = combineCapabilities(
        lifecycleAndProjectIo,
        WorkspaceModuleCapability::PersistsSettings);

    const WorkspaceModuleCapability programExportCaps = combineCapabilities(
        WorkspaceModuleCapability::Lifecycle,
        WorkspaceModuleCapability::NeedsDataManager,
        WorkspaceModuleCapability::NeedsMessageBus);

    workspaceModules_.push_back(
        {WorkspaceModuleKind::HandEye,
         [](QWidget* parent) { return new RobotHandEyeModule(parent); },
         nullptr,
         handEyeCaps,
         2,
         0,
         {},
         {}});

    workspaceModules_.push_back(
        {WorkspaceModuleKind::ModelViewer,
         [](QWidget* parent) { return new RobotModelViewerModule(parent); },
         nullptr,
         modelViewerCaps,
         0,
         1,
         [](RobotDocumentContext& ctx) {
             if (!ctx.modelViewerModule() || !ctx.applicationState())
             {
                 return;
             }
             ctx.modelViewerModule()->setDeviceRegistry(&ctx.applicationState()->deviceRegistry());
             ctx.modelViewerModule()->setUndoManager(ctx.undoManager());
             ctx.modelViewerModule()->setActiveArmIdProvider([ctx]() { return ctx.activeArmId(); });
         },
         {}});

    workspaceModules_.push_back(
        {WorkspaceModuleKind::DeviceLibrary,
         [](QWidget* parent) { return new RobotDeviceLibraryModule(parent); },
         nullptr,
         deviceLibraryCaps,
         1,
         2,
         [](RobotDocumentContext& ctx) {
             if (!ctx.deviceLibraryModule() || !ctx.applicationState())
             {
                 return;
             }
             ctx.deviceLibraryModule()->setJunExtractPrefix(ctx.documentId());
             ctx.deviceLibraryModule()->setApplicationState(ctx.applicationState());
             ctx.deviceLibraryModule()->setUndoManager(ctx.undoManager());
         },
         [](RobotDocumentContext& ctx) {
             if (ctx.deviceLibraryModule())
             {
                 ctx.deviceLibraryModule()->cleanupJunExtractDir();
             }
         }});

    workspaceModules_.push_back(
        {WorkspaceModuleKind::PointCloudProcessing,
         [](QWidget* parent) { return new RobotPointCloudProcessingModule(parent); },
         nullptr,
         lifecycleAndProjectIo,
         3,
         3,
         {},
         {}});

    workspaceModules_.push_back(
        {WorkspaceModuleKind::TpStrategy,
         [](QWidget* parent) { return new RobotTpStrategyModule(parent); },
         nullptr,
         lifecycleAndProjectIo,
         4,
         4,
         [](RobotDocumentContext& ctx) {
             if (!ctx.tpStrategyModule())
             {
                 return;
             }
             ctx.tpStrategyModule()->setPlanningEnvironmentRefresh([ctx]() mutable {
                 ctx.syncTpStrategyPlanningEnvironment();
             });
         },
         {}});

    workspaceModules_.push_back(
        {WorkspaceModuleKind::ProgramExport,
         [](QWidget* parent) { return new RobotProgramExportModule(parent); },
         nullptr,
         programExportCaps,
         -1,
         5,
         [](RobotDocumentContext& ctx) {
             if (!ctx.programExportModule() || !ctx.deviceLibraryModule())
             {
                 return;
             }
             ctx.programExportModule()->setExportHostWindow(ctx.window());
             ctx.programExportModule()->setExportProviders(
                 [ctx](const QString& armId) {
                     return ctx.deviceLibraryModule()->deviceRegistry().armDevice(armId);
                 },
                 [ctx]() { return ctx.deviceLibraryModule()->activeProgramSet(); },
                 [ctx]() { return ctx.deviceLibraryModule()->activeFrameSet(); });
         },
         {}});
}

void RobotDocument::createWorkspaceModules()
{
    for (WorkspaceModuleEntry& entry : workspaceModules_)
    {
        if (!entry.factory)
        {
            continue;
        }
        entry.module = entry.factory(window_);
        assignTypedModulePointer(entry);
    }
}

void RobotDocument::assignTypedModulePointer(WorkspaceModuleEntry& entry)
{
    switch (entry.kind)
    {
    case WorkspaceModuleKind::HandEye:
        handEyeModule_ = static_cast<RobotHandEyeModule*>(entry.module);
        break;
    case WorkspaceModuleKind::ModelViewer:
        modelViewerModule_ = static_cast<RobotModelViewerModule*>(entry.module);
        break;
    case WorkspaceModuleKind::DeviceLibrary:
        deviceLibraryModule_ = static_cast<RobotDeviceLibraryModule*>(entry.module);
        break;
    case WorkspaceModuleKind::PointCloudProcessing:
        pointCloudProcessingModule_ = static_cast<RobotPointCloudProcessingModule*>(entry.module);
        break;
    case WorkspaceModuleKind::TpStrategy:
        tpStrategyModule_ = static_cast<RobotTpStrategyModule*>(entry.module);
        break;
    case WorkspaceModuleKind::ProgramExport:
        programExportModule_ = static_cast<RobotProgramExportModule*>(entry.module);
        break;
    }
}

void RobotDocument::wireCommonModules()
{
    const auto markDirty = [this]() {
        QMetaObject::invokeMethod(
            this,
            [this]() { setDirty(true); },
            Qt::QueuedConnection);
    };

    for (WorkspaceModuleEntry& entry : workspaceModules_)
    {
        if (!entry.module)
        {
            continue;
        }
        if (moduleHasCapability(entry.capabilities, WorkspaceModuleCapability::NeedsDataManager))
        {
            entry.module->setDataManager(dataManager_);
        }
        if (moduleHasCapability(entry.capabilities, WorkspaceModuleCapability::NeedsMessageBus))
        {
            entry.module->setMessageBus(messageBus_);
        }
        if (moduleHasCapability(entry.capabilities, WorkspaceModuleCapability::Lifecycle))
        {
            entry.module->setDirtyNotifier(markDirty);
        }
    }
}

void RobotDocument::wireModuleSpecific()
{
    RobotDocumentContext context(*this);
    for (WorkspaceModuleEntry& entry : workspaceModules_)
    {
        if (entry.wire)
        {
            entry.wire(context);
        }
    }
}

bool RobotDocument::saveProjectAs(const QString& filePath, QString& errorMessage)
{
    errorMessage.clear();
    if (filePath.isEmpty())
    {
        errorMessage = QStringLiteral("工程路径为空。");
        return false;
    }

    RobotJunProjectWriter writer(filePath);
    if (!writer.isOpen())
    {
        errorMessage = writer.errorString();
        return false;
    }

    bool saveFailed = false;
    forEachModuleOrdered(WorkspaceModuleCapability::ProjectIO, false, [&](RobotWorkspaceModule& module) {
        if (saveFailed)
        {
            return;
        }
        QString moduleError;
        if (!module.saveToProject(writer, moduleError))
        {
            errorMessage = moduleError.isEmpty()
                ? QStringLiteral("模块 %1 保存失败。").arg(module.title())
                : moduleError;
            saveFailed = true;
        }
    });
    if (saveFailed)
    {
        return false;
    }

    if (!writer.finish())
    {
        errorMessage = writer.errorString();
        return false;
    }

    currentProjectPath_ = filePath;
    return true;
}

bool RobotDocument::openProject(const QString& filePath, QString& errorMessage)
{
    errorMessage.clear();

    RobotJunProjectReader reader(filePath);
    if (!reader.isValid())
    {
        errorMessage = reader.errorString();
        return false;
    }

    resetProject();

    bool loadFailed = false;
    forEachModuleOrdered(WorkspaceModuleCapability::ProjectIO, false, [&](RobotWorkspaceModule& module) {
        if (loadFailed)
        {
            return;
        }
        QString moduleError;
        if (!module.loadFromProject(reader, moduleError))
        {
            errorMessage = moduleError.isEmpty()
                ? QStringLiteral("模块 %1 加载失败。").arg(module.title())
                : moduleError;
            loadFailed = true;
        }
    });
    if (loadFailed)
    {
        return false;
    }

    currentProjectPath_ = filePath;
    return true;
}

void RobotDocument::resetProject()
{
    if (projectPreResetHook_)
    {
        projectPreResetHook_();
    }
    forEachModuleOrdered(WorkspaceModuleCapability::ProjectIO, true, [](RobotWorkspaceModule& module) {
        module.resetProjectData();
    });
    currentProjectPath_.clear();
}

RobotDocument::~RobotDocument()
{
    forEachModule(WorkspaceModuleCapability::Lifecycle, [](RobotWorkspaceModule& module) {
        module.setDirtyNotifier({});
    });
    RobotDocumentContext context(*this);
    for (const WorkspaceModuleEntry& entry : workspaceModules_)
    {
        if (entry.onDestroy)
        {
            entry.onDestroy(context);
        }
    }
}

void RobotDocument::connectModules()
{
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
    if (RobotDataManagerWidget* dataManagerWidget = modelViewerModule_->dataManagerWidget())
    {
        // dock 显隐是外壳自身职责，不经总线。
        connect(
            dataManagerWidget,
            &RobotDataManagerWidget::dockVisibilityToggleRequested,
            this,
            &RobotDocument::onDockVisibilityToggleRequested);
    }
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
    environment.shapeToWorldSceneMmByModelId = modelViewerModule_->modelShapeToWorldSceneMm();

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

    forEachDockBuildEntry([&](const WorkspaceModuleEntry& entry) {
        RobotWorkspaceModule* module = entry.module;
        if (!module)
        {
            return;
        }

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

            ModuleDock moduleDock;
            moduleDock.dock = dock;
            moduleDock.module = module;
            moduleDock.dockId = spec.dockId;
            moduleDock.preferredWidth = spec.preferredWidth;
            moduleDock.area = spec.area;
            moduleDock.tabGroup = spec.tabGroup;
            moduleDocks_.push_back(moduleDock);

            if (spec.role == RobotWorkspaceModule::DockRole::ArmProperties)
            {
                armPropertiesDock_ = dock;
                dock->setVisible(false);
            }
        }
    });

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
    QString activeDockId;
    for (const ModuleDock& entry : moduleDocks_)
    {
        if (entry.tabGroup == QStringLiteral("viewerLeft") && entry.dock &&
            entry.dock->windowTitle() == currentTabTitle)
        {
            activeDockId = entry.dockId;
            break;
        }
    }

    for (const ModuleDock& entry : moduleDocks_)
    {
        if (entry.tabGroup != QStringLiteral("viewerLeft") || !entry.module || entry.dockId.isEmpty())
        {
            continue;
        }
        if (entry.dockId == activeDockId)
        {
            entry.module->onDockActivated(entry.dockId, true);
        }
        else
        {
            entry.module->onDockDeactivated(entry.dockId);
        }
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
