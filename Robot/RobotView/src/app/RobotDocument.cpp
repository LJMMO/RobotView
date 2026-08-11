#include "app/RobotDocument.h"

#include "data/RobotDataManager.h"
#include "data/RobotDataObject.h"
#include "ui/RobotDataManagerWidget.h"
#include "ui/RobotDeviceLibraryModule.h"
#include "ui/RobotHandEyeModule.h"
#include "ui/RobotModelViewerModule.h"
#include "ui/RobotPointCloudProcessingModule.h"
#include "ui/RobotWorkspaceModule.h"

#include <QDockWidget>
#include <QHash>
#include <QMainWindow>
#include <QMetaObject>
#include <QTabBar>
#include <QTabWidget>
#include <QVBoxLayout>
#include <QUuid>

namespace
{
    constexpr int kViewportDockMinimumWidth = 280;

    void registerObject(
        RobotDataManager* manager,
        const QString& id,
        RobotDataSide side,
        RobotDataKind kind,
        const QString& name,
        const QString& parentId)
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
        manager->upsertObject(object);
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

    connectModules();

    window_->setCentralWidget(modelViewerModule_->centralWidget());

    modelViewerModule_->setDataManager(dataManager_);
    handEyeModule_->setDataManager(dataManager_);
    deviceLibraryModule_->setDataManager(dataManager_);
    pointCloudProcessingModule_->setDataManager(dataManager_);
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

    junDocument_.setModules(
        {modelViewerModule_, deviceLibraryModule_, handEyeModule_, pointCloudProcessingModule_});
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
}

void RobotDocument::connectModules()
{
    modelViewerModule_->setEmbeddedImagePreview(handEyeModule_->imagePreviewWidget());
    connect(
        handEyeModule_,
        &RobotHandEyeModule::imagePreviewAvailableChanged,
        modelViewerModule_,
        &RobotModelViewerModule::setImagePreviewAvailable);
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
        &RobotDeviceLibraryModule::armDeviceUpdated,
        modelViewerModule_,
        &RobotModelViewerModule::updateArmDevice);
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
        modelViewerModule_,
        &RobotModelViewerModule::showLogicInstructionProperties);
    connect(
        modelViewerModule_,
        &RobotModelViewerModule::logicInstructionEdited,
        deviceLibraryModule_,
        &RobotDeviceLibraryModule::onLogicInstructionEdited);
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
        deviceLibraryModule_,
        &RobotDeviceLibraryModule::programTrajectoryRecordingChanged,
        modelViewerModule_,
        &RobotModelViewerModule::setProgramTrajectoryRecording);
    connect(
        deviceLibraryModule_,
        &RobotDeviceLibraryModule::programTrajectoryCleared,
        modelViewerModule_,
        &RobotModelViewerModule::clearProgramTrajectory);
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
    }
    connect(
        handEyeModule_,
        &RobotHandEyeModule::yoloPointCloudClearRequested,
        modelViewerModule_,
        &RobotModelViewerModule::clearPointCloudModels);
}

void RobotDocument::buildModuleDocks()
{
    QHash<QString, QDockWidget*> tabGroups;

    const QList<RobotWorkspaceModule*> dockModules = {
        handEyeModule_,
        modelViewerModule_,
        deviceLibraryModule_,
        pointCloudProcessingModule_};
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
            moduleDocks_.push_back(entry);
        }
    }

    window_->setCorner(Qt::BottomLeftCorner, Qt::LeftDockWidgetArea);
    window_->setCorner(Qt::BottomRightCorner, Qt::RightDockWidgetArea);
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

void RobotDocument::connectViewerLeftDockTabs()
{
    if (!handEyeModule_ || !window_)
    {
        return;
    }

    const QString calibrationDockTitle = tr("手眼标定");
    for (QTabBar* tabBar : window_->findChildren<QTabBar*>())
    {
        bool hasCalibrationTab = false;
        for (int tabIndex = 0; tabIndex < tabBar->count(); ++tabIndex)
        {
            if (tabBar->tabText(tabIndex) == calibrationDockTitle)
            {
                hasCalibrationTab = true;
                break;
            }
        }
        if (!hasCalibrationTab)
        {
            continue;
        }

        connect(tabBar, &QTabBar::currentChanged, this, [this, tabBar](int index) {
            onViewerLeftDockTabChanged(tabBar, index);
        });

        onViewerLeftDockTabChanged(tabBar, tabBar->currentIndex());
    }
}

void RobotDocument::onViewerLeftDockTabChanged(QTabBar* tabBar, int index)
{
    if (!handEyeModule_ || !tabBar || index < 0 || index >= tabBar->count())
    {
        return;
    }

    handEyeModule_->setCalibrationDockActive(tabBar->tabText(index) == tr("手眼标定"));
}

void RobotDocument::registerFrontendObjects()
{
    if (!dataManager_)
    {
        return;
    }

    const QString pagesId = QStringLiteral("__frontend_pages__");
    const QString docksId = QStringLiteral("__frontend_docks__");

    registerObject(
        dataManager_,
        pagesId,
        RobotDataSide::Frontend,
        RobotDataKind::Collection,
        tr("页面"),
        RobotDataManager::frontendRootObjectId());
    registerObject(
        dataManager_,
        docksId,
        RobotDataSide::Frontend,
        RobotDataKind::Collection,
        tr("停靠面板"),
        RobotDataManager::frontendRootObjectId());

    registerObject(
        dataManager_,
        QStringLiteral("__frontend_page_%1__").arg(modelViewerModule_->moduleId()),
        RobotDataSide::Frontend,
        RobotDataKind::Page,
        modelViewerModule_->title(),
        pagesId);
    registerObject(
        dataManager_,
        QStringLiteral("__frontend_page_%1__").arg(handEyeModule_->moduleId()),
        RobotDataSide::Frontend,
        RobotDataKind::Page,
        handEyeModule_->title(),
        pagesId);

    for (const ModuleDock& entry : moduleDocks_)
    {
        if (!entry.dock)
        {
            continue;
        }
        registerObject(
            dataManager_,
            QStringLiteral("__frontend_dock_%1__").arg(entry.dock->objectName()),
            RobotDataSide::Frontend,
            RobotDataKind::Dock,
            entry.dock->windowTitle(),
            docksId);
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
