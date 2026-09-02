#include "ui/RobotModelViewerModule.h"

#include "device/RobotArmDevice.h"
#include "simulation/RobotArmFrameKinematics.h"

#include "ui/RobotOsgViewerWidget.h"
#include "ui/RobotOsgModelPropertiesPanel.h"
#include "ui/properties/RobotPropertyPage.h"
#include "ui/RobotPropertyPageIds.h"
#include "ui/RobotPropertyPagesInit.h"
#include "ui/properties/RobotPropertyPayloadTypes.h"
#include "ui/RobotTrajectoryPlanningPanel.h"
#include "model/RobotWorldFloorGrid.h"
#include "ui/RobotOsgMeshBuilder.h"
#include "io/RobotPlyPointCloudLoader.h"
#include "io/RobotPlyPointCloudWriter.h"
#include "ui/RobotDataManagerWidget.h"
#include "ui/RobotAppTheme.h"
#include "device/RobotDeviceRegistry.h"

#include "workspace/RobotOcctWorkspace.h"

#include "app/RobotAppSettings.h"
#include "app/RobotAppPaths.h"
#include "ui/osg/RobotOsgModelInfo.h"
#include "ui/osg/RobotViewportState.h"
#include "ui/RobotOsgGlCanvas.h"
#include "data/RobotDataManager.h"
#include "data/RobotDataObject.h"
#include "model/RobotPointCloudModel.h"
#include "model/RobotSceneModel.h"
#include "core/RobotColoredPointCloud.h"
#include "planning/RobotPointCloudNormalEstimator.h"
#include "planning/RobotFeatureRelativeHeightEstimator.h"
#include "io/RobotAppLogger.h"
#include "io/RobotJunProject.h"
#include "io/RobotOcctModelImporter.h"
#include "io/RobotOcctShapeSerializer.h"
#include "solid/RobotOcctSolidStore.h"
#include "ui/RobotImportProgressDialog.h"

#include "msg/RobotMessageBus.h"
#include "msg/RobotMessageTopics.h"
#include "events/RobotCommandEvents.h"
#include "events/RobotDataEvents.h"
#include "events/RobotFrameEvents.h"
#include "events/RobotSceneEvents.h"
#include "msg/RobotUndoTypes.h"
#include <TopoDS_Shape.hxx>

#include <QFileDialog>
#include <QFileInfo>
#include <QRegularExpression>
#include <QHBoxLayout>
#include <QJsonArray>
#include <QJsonObject>
#include <QJsonValue>
#include <QLabel>
#include <QMainWindow>
#include <QMessageBox>
#include <QPalette>
#include <QPushButton>
#include <QSet>
#include <QShortcut>
#include <QSizePolicy>
#include <QSplitter>
#include <QStatusBar>
#include <QUuid>
#include <QAbstractButton>
#include <QButtonGroup>
#include <QEvent>
#include <QVBoxLayout>
#include <QVariantMap>

#include <osg/Node>
#include <osg/ref_ptr>

namespace
{
    constexpr const char* kDataBackendSceneId = "__backend_scene__";

    void upsertDataObject(
        RobotDataManager* manager,
        const QString& id,
        RobotDataSide side,
        RobotDataKind kind,
        const QString& name,
        const QString& parentId,
        const QString& sourcePath = QString(),
        const QVariantMap& metadata = QVariantMap())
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
        object.sourcePath = sourcePath;
        object.metadata = metadata;
        manager->upsertObject(object);
    }

    RobotBoundingBox3d boundsFromModelInfo(const RobotOsgModelInfo& info)
    {
        RobotBoundingBox3d bounds;
        bounds.minX = info.boundsMinX;
        bounds.minY = info.boundsMinY;
        bounds.minZ = info.boundsMinZ;
        bounds.maxX = info.boundsMaxX;
        bounds.maxY = info.boundsMaxY;
        bounds.maxZ = info.boundsMaxZ;
        return bounds;
    }

    Pose6d poseFromModelInfo(const RobotOsgModelInfo& info)
    {
        Pose6d pose;
        pose.x = info.positionX;
        pose.y = info.positionY;
        pose.z = info.positionZ;
        pose.rx = info.rotationX;
        pose.ry = info.rotationY;
        pose.rz = info.rotationZ;
        return pose;
    }

    RobotSceneModelKind sceneModelKindFromInfo(const RobotOsgModelInfo& info)
    {
        switch (info.kind)
        {
        case RobotOsgModelKind::PointCloud:
            return RobotSceneModelKind::PointCloud;
        case RobotOsgModelKind::CadMesh:
            return RobotSceneModelKind::CadMesh;
        default:
            return RobotSceneModelKind::Unknown;
        }
    }

    void syncBackendModelFromInfo(
        RobotDataManager* manager,
        const RobotOsgModelInfo& info)
    {
        if (!manager || !info.isValid())
        {
            return;
        }

        // 特征法向叠加层仅用于视口显示，不进入数据管理器。
        if (info.id.contains(QStringLiteral("_featvis_")) ||
            info.id.contains(QStringLiteral("_block_")))
        {
            return;
        }

        std::shared_ptr<RobotSceneModel> model = manager->sceneModel(info.id);
        if (!model)
        {
            // 点云以数据管理器为准：禁止根据 OSG 节点凭空注册空点云。
            if (sceneModelKindFromInfo(info) == RobotSceneModelKind::PointCloud)
            {
                return;
            }
            model = robotCreateSceneModel(
                sceneModelKindFromInfo(info),
                info.id,
                info.name,
                info.sourcePath,
                boundsFromModelInfo(info),
                info.vertexCount,
                info.triangleCount);
            if (!model)
            {
                return;
            }
            manager->registerSceneModel(model, QString::fromLatin1(kDataBackendSceneId), false);
        }

        model->setName(info.name);
        model->setSourcePath(info.sourcePath);
        model->setPose(poseFromModelInfo(info));
        // 点云几何以 RobotPointCloudModel 内数据为准，不用 OSG 抽样统计覆盖。
        if (sceneModelKindFromInfo(info) != RobotSceneModelKind::PointCloud)
        {
            model->setBounds(boundsFromModelInfo(info));
            model->setMeshStats(info.vertexCount, info.triangleCount);
        }
        manager->upsertSceneModel(model, QString::fromLatin1(kDataBackendSceneId));
    }

    QString featureNormalOverlayId(const QString& modelId, int blockIndex)
    {
        return QStringLiteral("%1_featvis_%2").arg(modelId).arg(blockIndex);
    }

    QString featureSightOverlayId(const QString& modelId)
    {
        return QStringLiteral("%1_featsight").arg(modelId);
    }

    constexpr const char* kFeatureSightIdSuffix = "_featsight";

    void clearAllFeatureSightOverlays(RobotOsgViewerWidget* viewer)
    {
        if (!viewer)
        {
            return;
        }
        const QList<RobotOsgModelInfo> models = viewer->sceneModels();
        for (const RobotOsgModelInfo& info : models)
        {
            if (info.id.endsWith(QString::fromLatin1(kFeatureSightIdSuffix)))
            {
                viewer->removeModelById(info.id);
            }
        }
    }

    bool hasOsgModelId(RobotOsgViewerWidget* viewer, const QString& modelId)
    {
        if (!viewer || modelId.isEmpty())
        {
            return false;
        }
        const QList<RobotOsgModelInfo> models = viewer->sceneModels();
        for (const RobotOsgModelInfo& info : models)
        {
            if (info.id == modelId)
            {
                return true;
            }
        }
        return false;
    }

    void removePointCloudOverlayNodes(
        RobotOsgViewerWidget* viewer,
        RobotDataManager* manager,
        const QString& modelId)
    {
        if (!viewer || modelId.isEmpty())
        {
            return;
        }

        const QString featPrefix = modelId + QStringLiteral("_featvis_");
        const QString blockPrefix = modelId + QStringLiteral("_block_");
        const QString sightId = featureSightOverlayId(modelId);
        const QList<RobotOsgModelInfo> models = viewer->sceneModels();
        for (const RobotOsgModelInfo& info : models)
        {
            if (!info.id.startsWith(featPrefix) &&
                !info.id.startsWith(blockPrefix) &&
                info.id != sightId)
            {
                continue;
            }
            viewer->removeModelById(info.id);
            if (manager)
            {
                manager->removeSceneModel(info.id);
            }
        }
    }

    void removePointCloudDisplayNodes(
        RobotOsgViewerWidget* viewer,
        RobotDataManager* manager,
        const QString& modelId)
    {
        if (!viewer || modelId.isEmpty())
        {
            return;
        }

        viewer->removeModelById(modelId);
        removePointCloudOverlayNodes(viewer, manager, modelId);
    }
}

RobotModelViewerModule::RobotModelViewerModule(QWidget* parent)
    : QWidget(parent)
{
    robotInitPropertyPanel();
    viewportCentralPage_ = new QWidget;
    viewportCentralPage_->setAutoFillBackground(true);
    applyViewportPageTheme();

    auto* pageLayout = new QVBoxLayout(viewportCentralPage_);
    pageLayout->setContentsMargins(8, 8, 8, 8);
    pageLayout->setSpacing(8);

    setupViewportModeBar(pageLayout);

    viewportSplitter_ = new QSplitter(Qt::Horizontal);
    viewportSplitter_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    viewportSplitter_->setChildrenCollapsible(false);
    viewportSplitter_->setHandleWidth(6);

    osgViewer_ = new RobotOsgViewerWidget;
    osgViewer_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    osgViewer_->setMinimumSize(320, 280);
    osgViewer_->setOcctWorkspace(&occtWorkspace_);
    viewportSplitter_->addWidget(osgViewer_);
    viewportSplitter_->setStretchFactor(0, 1);
    pageLayout->addWidget(viewportSplitter_, 1);
    osgViewer_->setActive(false);

    viewportCentralPage_->installEventFilter(this);

    modelPropertiesPanel_ = new RobotOsgModelPropertiesPanel;
    dataManagerWidget_ = new RobotDataManagerWidget;
    trajectoryPlanningPanel_ = new RobotTrajectoryPlanningPanel;

    connect(osgViewer_, &RobotOsgViewerWidget::modelSelected, this, [this](const RobotOsgModelInfo& info) {
        if (!modelPropertiesPanel_)
        {
            return;
        }
        if (!info.isValid())
        {
            modelPropertiesPanel_->clearSelection();
            return;
        }
        const QString pageId = (info.kind == RobotOsgModelKind::PoseWaypoint)
            ? RobotPropertyPageIds::PoseWaypoint
            : RobotPropertyPageIds::CadModel;
        modelPropertiesPanel_->showSelection(RobotPropertyPayload::make(pageId, info));
    });
    connect(osgViewer_, &RobotOsgViewerWidget::modelSelectionCleared, modelPropertiesPanel_, &RobotOsgModelPropertiesPanel::clearSelection);
    connect(osgViewer_, &RobotOsgViewerWidget::modelTransformChanged, this, [this](const RobotOsgModelInfo& info) {
        if (!modelPropertiesPanel_ || !info.isValid())
        {
            return;
        }
        const QString pageId = (info.kind == RobotOsgModelKind::PoseWaypoint)
            ? RobotPropertyPageIds::PoseWaypoint
            : RobotPropertyPageIds::CadModel;
        modelPropertiesPanel_->updateSelection(RobotPropertyPayload::make(pageId, info));
    });
    connect(osgViewer_, &RobotOsgViewerWidget::poseWaypointTransformed, this, &RobotModelViewerModule::poseWaypointTransformed);
    connect(
        osgViewer_,
        &RobotOsgViewerWidget::poseWaypointTransformGestureEnded,
        this,
        &RobotModelViewerModule::recordPoseWaypointTransformUndo);
    connect(osgViewer_, &RobotOsgViewerWidget::poseWaypointSelected, this, &RobotModelViewerModule::poseWaypointSelected);
    connect(osgViewer_, &RobotOsgViewerWidget::armJointsEdited, this, &RobotModelViewerModule::armJointsEdited);
    connect(osgViewer_, &RobotOsgViewerWidget::armJointsGestureEnded, this, &RobotModelViewerModule::recordArmJointsUndo);
    connect(osgViewer_, &RobotOsgViewerWidget::armJointsEdited, this, [this](const std::shared_ptr<RobotArmDevice>& arm) {
        refreshArmFrameOverlays(arm);
    });
    connect(osgViewer_, &RobotOsgViewerWidget::programPlayRequested, this, &RobotModelViewerModule::programPlayRequested);
    connect(osgViewer_, &RobotOsgViewerWidget::programPauseRequested, this, &RobotModelViewerModule::programPauseRequested);
    connect(osgViewer_, &RobotOsgViewerWidget::programStopRequested, this, &RobotModelViewerModule::programStopRequested);
    connect(
        osgViewer_,
        &RobotOsgViewerWidget::programPlaybackSpeedChanged,
        this,
        &RobotModelViewerModule::programPlaybackSpeedChanged);
    connect(osgViewer_, &RobotOsgViewerWidget::modelSelected, this, &RobotModelViewerModule::onViewportModelSelected);
    connect(osgViewer_, &RobotOsgViewerWidget::modelSelectionCleared, this, &RobotModelViewerModule::onViewportModelSelectionCleared);
    connect(osgViewer_, &RobotOsgViewerWidget::sceneModelsChanged, this, &RobotModelViewerModule::refreshSceneObjects);
    connect(osgViewer_, &RobotOsgViewerWidget::cadFeatureEdgePicked, this, &RobotModelViewerModule::cadFeatureEdgePicked);
    connect(osgViewer_, &RobotOsgViewerWidget::cadFeatureFacePicked, this, &RobotModelViewerModule::cadFeatureFacePicked);
    connect(modelPropertiesPanel_, &RobotOsgModelPropertiesPanel::propertyPreviewChanged,
            this, &RobotModelViewerModule::propertyPreviewChanged);
    connect(modelPropertiesPanel_, &RobotOsgModelPropertiesPanel::propertyCommitted,
            this, &RobotModelViewerModule::propertyCommitted);
    connect(modelPropertiesPanel_, &RobotOsgModelPropertiesPanel::propertyPreviewChanged, this, [this](const RobotPropertyPayload& payload) {
        if (!osgViewer_)
        {
            return;
        }
        if (payload.pageId() != RobotPropertyPageIds::CadModel &&
            payload.pageId() != RobotPropertyPageIds::PoseWaypoint)
        {
            return;
        }
        RobotOsgModelPreviewData preview;
        if (!payload.tryGet(preview))
        {
            return;
        }
        if (preview.kind == RobotOsgModelPreviewData::Kind::Position)
        {
            osgViewer_->setModelPosition(preview.x, preview.y, preview.z);
        }
        else
        {
            osgViewer_->setModelRotation(preview.x, preview.y, preview.z);
        }
    });
    // 罗盘拖动会高频触发；脏标记本身幂等，但避免与属性面板回写形成同步重入。
    connect(
        osgViewer_,
        &RobotOsgViewerWidget::modelTransformChanged,
        this,
        [this](const RobotOsgModelInfo&) { notifyDirty(); },
        Qt::QueuedConnection);

    connect(dataManagerWidget_, &RobotDataManagerWidget::sceneObjectActivated, this, &RobotModelViewerModule::onSceneObjectActivated);
    connect(dataManagerWidget_, &RobotDataManagerWidget::sceneObjectDeleteRequested, this, &RobotModelViewerModule::onSceneObjectDeleteRequested);
    connect(dataManagerWidget_, &RobotDataManagerWidget::clearSceneRequested, this, &RobotModelViewerModule::onClearSceneRequested);
    connect(dataManagerWidget_, &RobotDataManagerWidget::objectSelectionCleared, this, [this]() {
        if (osgViewer_)
        {
            osgViewer_->clearSelection();
        }
        if (modelPropertiesPanel_)
        {
            modelPropertiesPanel_->clearSelection();
        }
        Q_EMIT viewportSelectionCleared();
    });
    connect(
        trajectoryPlanningPanel_,
        &RobotTrajectoryPlanningPanel::computeNormalsRequested,
        this,
        &RobotModelViewerModule::onComputeNormalsRequested);
    connect(
        trajectoryPlanningPanel_,
        &RobotTrajectoryPlanningPanel::computeFeatureHeightRequested,
        this,
        &RobotModelViewerModule::onComputeFeatureHeightRequested);
    connect(
        trajectoryPlanningPanel_,
        &RobotTrajectoryPlanningPanel::exportFeatureCloudRequested,
        this,
        &RobotModelViewerModule::onExportFeatureCloudRequested);
    connect(
        trajectoryPlanningPanel_,
        &RobotTrajectoryPlanningPanel::featureSightLinesRequested,
        this,
        &RobotModelViewerModule::onFeatureSightLinesRequested);

    escClearSelectionShortcut_ = new QShortcut(QKeySequence(Qt::Key_Escape), this);
    escClearSelectionShortcut_->setContext(Qt::WidgetWithChildrenShortcut);
    escClearSelectionShortcut_->setEnabled(false);
    connect(escClearSelectionShortcut_, &QShortcut::activated, this, [this]() {
        if (osgViewer_ && !osgViewer_->selectedModelId().isEmpty())
        {
            osgViewer_->clearSelection();
        }
    });
}

QString RobotModelViewerModule::moduleId() const
{
    return QStringLiteral("modelviewer");
}

QString RobotModelViewerModule::title() const
{
    return tr("三维预览");
}

QWidget* RobotModelViewerModule::centralWidget()
{
    return viewportCentralPage_;
}

QList<RobotWorkspaceModule::DockSpec> RobotModelViewerModule::docks() const
{
    DockSpec properties;
    properties.title = tr("属性");
    properties.widget = modelPropertiesPanel_;
    properties.area = Qt::LeftDockWidgetArea;
    properties.preferredWidth = 320;
    properties.tabGroup = QStringLiteral("viewerLeft");

    DockSpec dataManager;
    dataManager.title = tr("数据管理器");
    dataManager.widget = dataManagerWidget_;
    dataManager.area = Qt::LeftDockWidgetArea;
    dataManager.preferredWidth = 320;
    dataManager.tabGroup = QStringLiteral("viewerLeft");

    DockSpec trajectoryPlan;
    trajectoryPlan.title = tr("轨迹规划");
    trajectoryPlan.widget = trajectoryPlanningPanel_;
    trajectoryPlan.area = Qt::LeftDockWidgetArea;
    trajectoryPlan.preferredWidth = 320;
    trajectoryPlan.tabGroup = QStringLiteral("viewerLeft");

    return {properties, dataManager, trajectoryPlan};
}

void RobotModelViewerModule::setupViewportModeBar(QVBoxLayout* pageLayout)
{
    viewportModeBar_ = new QWidget;
    auto* barLayout = new QHBoxLayout(viewportModeBar_);
    barLayout->setContentsMargins(0, 0, 0, 0);
    barLayout->setSpacing(8);

    auto* label = new QLabel(tr("中心视图:"));
    viewportModeLabel_ = label;
    barLayout->addWidget(label);

    showOsgButton_ = new QPushButton(tr("显示三维"));
    showImageButton_ = new QPushButton(tr("显示图像"));
    showBothButton_ = new QPushButton(tr("同时显示"));
    showOsgButton_->setCheckable(true);
    showImageButton_->setCheckable(true);
    showBothButton_->setCheckable(true);
    showOsgButton_->setChecked(true);

    viewportModeGroup_ = new QButtonGroup(this);
    viewportModeGroup_->setExclusive(true);
    viewportModeGroup_->addButton(showOsgButton_, static_cast<int>(ViewportDisplayMode::Osg));
    viewportModeGroup_->addButton(showImageButton_, static_cast<int>(ViewportDisplayMode::Image));
    viewportModeGroup_->addButton(showBothButton_, static_cast<int>(ViewportDisplayMode::Both));

    barLayout->addWidget(showOsgButton_);
    barLayout->addWidget(showImageButton_);
    barLayout->addWidget(showBothButton_);
    barLayout->addStretch(1);
    pageLayout->addWidget(viewportModeBar_);

    connect(viewportModeGroup_, QOverload<QAbstractButton*>::of(&QButtonGroup::buttonClicked), this,
        [this](QAbstractButton* button) {
            if (!button || !viewportModeGroup_)
            {
                return;
            }
            setViewportDisplayMode(static_cast<ViewportDisplayMode>(viewportModeGroup_->id(button)));
        });
    updateViewportModeButtons();
}

RobotModelViewerModule::ViewportDisplayMode RobotModelViewerModule::viewportDisplayMode() const
{
    return displayMode_;
}

void RobotModelViewerModule::setViewportDisplayMode(ViewportDisplayMode mode)
{
    if (displayMode_ == mode)
    {
        applyViewportDisplayMode();
        return;
    }

    displayMode_ = mode;
    updateViewportModeButtons();
    applyViewportDisplayMode();
}

void RobotModelViewerModule::setImagePreviewAvailable(bool available)
{
    imagePreviewAvailable_ = available;
    updateViewportModeButtons();
    if (!available && displayMode_ != ViewportDisplayMode::Osg)
    {
        setViewportDisplayMode(ViewportDisplayMode::Osg);
    }
}

void RobotModelViewerModule::showOsgViewport()
{
    setViewportDisplayMode(ViewportDisplayMode::Osg);
}

void RobotModelViewerModule::showImageViewport()
{
    setViewportDisplayMode(ViewportDisplayMode::Image);
}

void RobotModelViewerModule::showBothViewports()
{
    setViewportDisplayMode(ViewportDisplayMode::Both);
}

void RobotModelViewerModule::updateViewportModeButtons()
{
    if (showOsgButton_)
    {
        showOsgButton_->setChecked(displayMode_ == ViewportDisplayMode::Osg);
    }
    if (showImageButton_)
    {
        showImageButton_->setEnabled(imagePreviewAvailable_);
        showImageButton_->setChecked(displayMode_ == ViewportDisplayMode::Image);
    }
    if (showBothButton_)
    {
        showBothButton_->setEnabled(imagePreviewAvailable_);
        showBothButton_->setChecked(displayMode_ == ViewportDisplayMode::Both);
    }
}

void RobotModelViewerModule::applyViewportDisplayMode()
{
    if (!viewportSplitter_ || !osgViewer_)
    {
        return;
    }

    const int totalWidth = qMax(viewportSplitter_->width(), 640);
    const int halfWidth = totalWidth / 2;

    switch (displayMode_)
    {
    case ViewportDisplayMode::Osg:
        viewportSplitter_->setSizes({totalWidth, 0});
        if (embeddedImagePreview_)
        {
            embeddedImagePreview_->hide();
        }
        if (viewportActive_)
        {
            osgViewer_->setActive(true);
        }
        break;
    case ViewportDisplayMode::Image:
        if (embeddedImagePreview_)
        {
            embeddedImagePreview_->show();
            viewportSplitter_->setSizes({0, totalWidth});
        }
        else
        {
            viewportSplitter_->setSizes({totalWidth, 0});
        }
        osgViewer_->setActive(false);
        break;
    case ViewportDisplayMode::Both:
        if (embeddedImagePreview_)
        {
            embeddedImagePreview_->show();
            viewportSplitter_->setSizes({halfWidth, halfWidth});
            if (viewportActive_)
            {
                osgViewer_->setActive(true);
            }
        }
        else
        {
            viewportSplitter_->setSizes({totalWidth, 0});
            if (viewportActive_)
            {
                osgViewer_->setActive(true);
            }
        }
        break;
    }
}

bool RobotModelViewerModule::eventFilter(QObject* watched, QEvent* event)
{
    if (watched == viewportCentralPage_ && event->type() == QEvent::Resize)
    {
        applyViewportDisplayMode();
    }
    return QWidget::eventFilter(watched, event);
}

void RobotModelViewerModule::setEmbeddedImagePreview(QWidget* imagePreviewWidget)
{
    if (embeddedImagePreview_ == imagePreviewWidget)
    {
        return;
    }

    if (embeddedImagePreview_ && viewportSplitter_)
    {
        embeddedImagePreview_->hide();
        embeddedImagePreview_->setParent(nullptr);
    }

    embeddedImagePreview_ = imagePreviewWidget;
    if (embeddedImagePreview_ && viewportSplitter_)
    {
        embeddedImagePreview_->setMinimumSize(320, 280);
        embeddedImagePreview_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
        viewportSplitter_->addWidget(embeddedImagePreview_);
        viewportSplitter_->setStretchFactor(1, 1);
        applyViewportDisplayMode();
    }
}

void RobotModelViewerModule::setUndoManager(RobotUndoManager* manager)
{
    undoManager_ = manager;
    bindUndoManager();
}

void RobotModelViewerModule::setActiveArmIdProvider(std::function<QString()> provider)
{
    activeArmIdProvider_ = std::move(provider);
}

RobotPropertyPayload RobotModelViewerModule::propertyCommitBaseline(const QString& pageId) const
{
    if (!modelPropertiesPanel_)
    {
        return RobotPropertyPayload();
    }

    RobotPropertyPage* page = modelPropertiesPanel_->pageForId(pageId);
    if (!page || page->baselinePayload().isNull())
    {
        return RobotPropertyPayload();
    }

    return page->baselinePayload();
}

void RobotModelViewerModule::bindUndoManager()
{
    if (!undoManager_ || undoManagerBound_)
    {
        return;
    }
    undoManagerBound_ = true;
    connect(
        undoManager_,
        &RobotUndoManager::mutationApplied,
        this,
        &RobotModelViewerModule::onUndoMutationApplied);
    connect(undoManager_, &RobotUndoManager::undoRedoChanged, this, [this]() {
        syncViewportUndoRedoToolbar();
    });

    if (!osgViewer_)
    {
        return;
    }

    connect(
        osgViewer_,
        &RobotOsgViewerWidget::viewportGestureEnded,
        this,
        &RobotModelViewerModule::recordViewportUndo);
    connect(osgViewer_, &RobotOsgViewerWidget::undoRequested, this, [this]() {
        if (undoManager_ && messageBus())
        {
            undoManager_->undo(messageBus());
        }
    });
    connect(osgViewer_, &RobotOsgViewerWidget::redoRequested, this, [this]() {
        if (undoManager_ && messageBus())
        {
            undoManager_->redo(messageBus());
        }
    });
    syncViewportUndoRedoToolbar();
}

void RobotModelViewerModule::syncViewportUndoRedoToolbar()
{
    if (!osgViewer_ || !undoManager_)
    {
        return;
    }

    const QString undoText = undoManager_->canUndo()
        ? tr("撤销: %1").arg(undoManager_->undoDescription())
        : QString();
    const QString redoText = undoManager_->canRedo()
        ? tr("重做: %1").arg(undoManager_->redoDescription())
        : QString();
    osgViewer_->setUndoRedoState(
        undoManager_->canUndo(),
        undoManager_->canRedo(),
        undoText,
        redoText);
}

void RobotModelViewerModule::onPropertyPayloadCommitted(const RobotPropertyPayload& payload)
{
    publishMessage(RobotMessageTopics::propertyCommit(payload.pageId()), payload);
}

void RobotModelViewerModule::onUndoMutationApplied(
    const QString& topic,
    const RobotPropertyPayload& payload)
{
    if (topic == RobotMessageTopics::ViewportChanged())
    {
        RobotViewportState state;
        if (payload.tryGet(state) && osgViewer_)
        {
            osgViewer_->applyViewportState(state);
        }
        return;
    }

    if (!topic.startsWith(QLatin1String("property/commit/")) || !modelPropertiesPanel_)
    {
        return;
    }

    modelPropertiesPanel_->applyPropertyMutation(payload);
}

void RobotModelViewerModule::recordPoseWaypointTransformUndo(
    const QString& id,
    const Pose6d& beforePose,
    const Pose6d& afterPose,
    const QString& armId)
{
    if (!undoManager_)
    {
        return;
    }

    RobotPoseWaypointData before;
    before.id = id;
    before.poseMeters = beforePose;
    before.armId = armId;
    RobotPoseWaypointData after = before;
    after.poseMeters = afterPose;

    undoManager_->pushAndPublish(
        messageBus(),
        RobotUndoCommandIds::WaypointTransform,
        RobotMessageTopics::PoseWaypointTransformed(),
        moduleId(),
        RobotPropertyPayload::make(RobotPropertyPageIds::PoseWaypoint, before),
        RobotPropertyPayload::make(RobotPropertyPageIds::PoseWaypoint, after),
        QStringLiteral("waypoint.transform|") + id,
        tr("移动运动点位"),
        id);
}

void RobotModelViewerModule::recordArmJointsUndo(
    const QString& armId,
    const std::vector<double>& beforeJoints,
    const std::vector<double>& afterJoints)
{
    if (!undoManager_ || armId.isEmpty())
    {
        return;
    }

    RobotArmJointState before;
    before.arm.armId = armId;
    before.jointValues = beforeJoints;
    if (activeFrameSetProvider_)
    {
        before.frameSet = activeFrameSetProvider_();
    }

    RobotArmJointState after = before;
    after.jointValues = afterJoints;

    undoManager_->pushAndPublish(
        messageBus(),
        RobotUndoCommandIds::JointsEdit,
        RobotMessageTopics::armTopic(armId, RobotMessageTopics::ArmJointsEdited()),
        moduleId(),
        RobotPropertyPayload::make(RobotPropertyPageIds::ArmBasic, before),
        RobotPropertyPayload::make(RobotPropertyPageIds::ArmBasic, after),
        QStringLiteral("joints.edit|") + armId,
        tr("编辑关节"),
        armId);
}

void RobotModelViewerModule::recordViewportUndo(
    const RobotViewportState& before,
    const RobotViewportState& after,
    RobotViewportUndoMerge merge)
{
    if (!undoManager_ || !before.valid || !after.valid)
    {
        return;
    }
    if (RobotOsgGlCanvas::viewportStatesEqual(before, after))
    {
        return;
    }

    const QString mergeKey = merge == RobotViewportUndoMerge::Continuous
        ? QStringLiteral("viewport.view.wheel")
        : QString();

    undoManager_->pushRecord(
        RobotUndoCommandIds::ViewportView,
        RobotMessageTopics::ViewportChanged(),
        RobotPropertyPayload::make(RobotPropertyPageIds::Viewport, before),
        RobotPropertyPayload::make(RobotPropertyPageIds::Viewport, after),
        mergeKey,
        tr("调整视场"));
}

void RobotModelViewerModule::setMessageBus(RobotMessageBus* bus)
{
    RobotWorkspaceModule::setMessageBus(bus);
    bindMessageBus();
}

void RobotModelViewerModule::bindMessageBus()
{
    RobotMessageBus* bus = messageBus();
    if (!bus || messageBusBound_)
    {
        return;
    }
    messageBusBound_ = true;

    // 属性宿主：任何模块发布的选中都落到左侧「属性」停靠框。
    bus->subscribe(
        RobotMessageTopics::propertySelectAny(),
        [this](const RobotMessageEnvelope& envelope) { showPropertySelection(envelope.payload); });

    // 属性页提交与预览转成总线消息，由拥有该对象的模块订阅回写。
    connect(this, &RobotModelViewerModule::propertyCommitted, this,
        &RobotModelViewerModule::onPropertyPayloadCommitted);
    connect(this, &RobotModelViewerModule::propertyPreviewChanged, this,
        [this](const RobotPropertyPayload& payload) {
            publishMessage(RobotMessageTopics::propertyPreview(payload.pageId()), payload);
        });

    // 本模块自有对象经 Service 确认后的 view 事件刷新，不再订阅 property/commit。
    bus->subscribeTyped<RobotSceneFloorGridUpdatedEvent>(
        RobotMessageTopics::SceneFloorGridUpdated(),
        [this](const RobotSceneFloorGridUpdatedEvent& event) {
            applyWorldFloorGridParams(event.params);
            notifyDirty();
        });
    bus->subscribeTyped<RobotSceneCadModelUpdatedEvent>(
        RobotMessageTopics::SceneCadModelUpdated(),
        [this](const RobotSceneCadModelUpdatedEvent&) { notifyDirty(); });
    bus->subscribe(
        RobotMessageTopics::ScenePoseWaypointPropsUpdated(),
        [this](const RobotMessageEnvelope&) { notifyDirty(); });
    bus->subscribeTyped<RobotArmFrameUpdatedEvent>(
        RobotMessageTopics::ProgramFrameUpdated(),
        [this](const RobotArmFrameUpdatedEvent& event) {
            const std::shared_ptr<RobotArmDevice> arm =
                deviceRegistry_ ? deviceRegistry_->armDevice(event.armId) : nullptr;
            const RobotArmFrameSet frameSet =
                activeFrameSetProvider_ ? activeFrameSetProvider_() : RobotArmFrameSet::createDefault();
            syncArmFrameAxes(event.armId, arm, frameSet);
            if (arm && arm->id() == event.armId)
            {
                updateArmDevice(arm);
            }
        });

    bindDeviceMessageBus();

    bus->subscribeTyped<RobotDataPointCloudReadyEvent>(
        RobotMessageTopics::DataPointCloudReady(),
        [this](const RobotDataPointCloudReadyEvent& event) {
            displayPointCloudById(event.modelId);
        });

    bus->subscribeTyped<RobotCommandTpPreviewPathResult>(
        RobotMessageTopics::CommandTpPreviewPathResult(),
        [this](const RobotCommandTpPreviewPathResult& result) {
            setPolishingPathPreview(result.posesMeters);
        });
    bus->subscribeTyped<RobotCommandTpCadFeaturePickRequest>(
        RobotMessageTopics::CommandTpCadFeaturePickRequest(),
        [this](const RobotCommandTpCadFeaturePickRequest& request) {
            setCadFeaturePickMode(request.pickKind, QString(), request.continuous);
        });
    bus->subscribe(
        RobotMessageTopics::CommandTpCadFeaturePickStop(),
        [this](const RobotMessageEnvelope&) { setCadFeaturePickMode(0, QString()); });
    bus->subscribe(
        RobotMessageTopics::CommandHandEyeClearPointCloudRequest(),
        [this](const RobotMessageEnvelope&) { clearPointCloudModels(); });
    bus->subscribe(
        RobotMessageTopics::DataPointCloudRemoved(),
        [this](const RobotMessageEnvelope&) { clearPointCloudModels(); });

    bus->subscribe(
        RobotMessageTopics::CommandImportPointCloudRequest(),
        [this](const RobotMessageEnvelope&) { importPointCloud(); });
    bus->subscribe(
        RobotMessageTopics::CommandImportCadModelRequest(),
        [this](const RobotMessageEnvelope&) { importCadModel(); });
    bus->subscribe(
        RobotMessageTopics::CommandExportPointCloudRequest(),
        [this](const RobotMessageEnvelope&) { exportPointCloud(); });

    connect(this, &RobotModelViewerModule::cadFeatureEdgePicked, this,
        [this](const QString& modelId, int edgeIndex) {
            RobotCommandTpCadFeaturePicked picked;
            picked.modelId = modelId;
            picked.edgeIndex = edgeIndex;
            publishMessage(
                RobotMessageTopics::CommandTpCadFeaturePicked(),
                RobotPropertyPayload::make(QStringLiteral("cadFeaturePicked"), picked));
        });
    connect(this, &RobotModelViewerModule::cadFeatureFacePicked, this,
        [this](const QString& modelId, int faceIndex) {
            RobotCommandTpCadFeaturePicked picked;
            picked.modelId = modelId;
            picked.faceIndex = faceIndex;
            publishMessage(
                RobotMessageTopics::CommandTpCadFeaturePicked(),
                RobotPropertyPayload::make(QStringLiteral("cadFeaturePicked"), picked));
        });
}

void RobotModelViewerModule::bindDeviceMessageBus()
{
    RobotMessageBus* bus = messageBus();
    if (!bus)
    {
        return;
    }

    // 载荷只带 armId，真对象在此按 ID 解析，故设备句柄从不上总线。
    const auto resolveArm = [this](const RobotArmDeviceRef& ref) {
        return deviceRegistry_ ? deviceRegistry_->armDevice(ref.armId) : nullptr;
    };

    const auto publishEndEffector = [this](const std::shared_ptr<RobotArmDevice>& arm, const RobotArmFrameSet& frameSet) {
        RobotArmBasicEndEffectorUpdate update;
        update.poseMeters = RobotArmFrameKinematics::activeToolTcpInBase(arm->endEffectorPose(), frameSet);
        updatePropertySelection(RobotPropertyPayload::make(RobotPropertyPageIds::ArmBasic, update));
    };

    bus->subscribeTyped<RobotArmDeviceState>(
        RobotMessageTopics::armTopicAny(RobotMessageTopics::ArmReady()),
        [this, resolveArm, publishEndEffector](const RobotArmDeviceState& state) {
            const std::shared_ptr<RobotArmDevice> arm = resolveArm(state.arm);
            if (!arm)
            {
                return;
            }
            displayArmDevice(arm);
            showPropertySelection(RobotPropertyPayload::make(RobotPropertyPageIds::ArmBasic, state.arm));
            syncArmFrameAxes(state.arm.armId, arm, state.frameSet);
            publishEndEffector(arm, state.frameSet);
        });
    bus->subscribeTyped<RobotArmDeviceState>(
        RobotMessageTopics::armTopicAny(RobotMessageTopics::ArmUpdated()),
        [this, resolveArm, publishEndEffector](const RobotArmDeviceState& state) {
            const std::shared_ptr<RobotArmDevice> arm = resolveArm(state.arm);
            if (!arm)
            {
                return;
            }
            updateArmDevice(arm);
            publishEndEffector(arm, state.frameSet);
            syncArmFrameAxes(state.arm.armId, arm, state.frameSet);
        });
    bus->subscribeTyped<RobotArmDeviceRef>(
        RobotMessageTopics::armTopicAny(RobotMessageTopics::ArmRemoved()),
        [this](const RobotArmDeviceRef& ref) {
            clearArmFrameAxes(ref.armId);
            removeArmDevice(ref.armId);
        });
    bus->subscribeTyped<RobotArmJointState>(
        RobotMessageTopics::armTopicAny(RobotMessageTopics::ArmSimulationPose()),
        [this, resolveArm](const RobotArmJointState& state) {
            const std::shared_ptr<RobotArmDevice> arm = resolveArm(state.arm);
            if (!arm)
            {
                return;
            }
            updateArmSimulationPose(arm, state.frameSet);
        });
    bus->subscribeTyped<RobotArmDeviceState>(
        RobotMessageTopics::armTopicAny(RobotMessageTopics::ArmFrameSetChanged()),
        [this, resolveArm, publishEndEffector](const RobotArmDeviceState& state) {
            const std::shared_ptr<RobotArmDevice> arm = resolveArm(state.arm);
            syncArmFrameAxes(state.arm.armId, arm, state.frameSet);
            if (arm && arm->id() == state.arm.armId)
            {
                updateArmDevice(arm);
                publishEndEffector(arm, state.frameSet);
            }
        });

    bus->subscribe(
        RobotMessageTopics::ScenePoseWaypointUpdated(),
        [this](const RobotMessageEnvelope& envelope) {
            RobotPoseWaypointData data;
            if (envelope.payload.tryGet(data))
            {
                if (!data.name.isEmpty())
                {
                    displayPoseWaypoint(data.id, data.name, data.poseMeters, data.armId);
                }
                else if (!data.id.isEmpty())
                {
                    displayPoseWaypoint(data.id, data.id, data.poseMeters, data.armId);
                }
                return;
            }
            QString id;
            if (envelope.payload.tryGet(id))
            {
                removePoseWaypoint(id);
            }
        });
    bus->subscribeTyped<QString>(
        RobotMessageTopics::PoseWaypointActivated(),
        [this](const QString& id) { selectPoseWaypoint(id); });
    bus->subscribe(
        RobotMessageTopics::InstructionSelectionCleared(),
        [this](const RobotMessageEnvelope&) { onInstructionSelectionCleared(); });
    bus->subscribeTyped<bool>(
        RobotMessageTopics::ProgramTrajectoryRecording(),
        [this](const bool& enabled) { setProgramTrajectoryRecording(enabled); });
    bus->subscribe(
        RobotMessageTopics::ProgramTrajectoryCleared(),
        [this](const RobotMessageEnvelope&) { clearProgramTrajectory(); });

    // 发布侧：视口里的编辑与播放控制。
    connect(this, &RobotModelViewerModule::poseWaypointTransformed, this,
        [this](const QString& id, const Pose6d& poseMeters, const QString& armId) {
            RobotPoseWaypointData data;
            data.id = id;
            data.poseMeters = poseMeters;
            data.armId = armId;
            publishMessage(
                RobotMessageTopics::PoseWaypointTransformed(),
                RobotPropertyPayload::make(RobotPropertyPageIds::PoseWaypoint, data));
        });
    connect(this, &RobotModelViewerModule::poseWaypointSelected, this,
        [this](const QString& id) {
            publishMessage(
                RobotMessageTopics::PoseWaypointSelected(),
                RobotPropertyPayload::make(RobotPropertyPageIds::PoseWaypoint, id));
        });
    connect(this, &RobotModelViewerModule::viewportSelectionCleared, this,
        [this]() {
            publishMessage(
                RobotMessageTopics::ViewportSelectionCleared(),
                RobotPropertyPayload::make(RobotPropertyPageIds::Empty, QString()));
        });
    connect(this, &RobotModelViewerModule::armJointsEdited, this,
        [this](const std::shared_ptr<RobotArmDevice>& arm) {
            if (!arm)
            {
                return;
            }
            RobotArmJointState state;
            state.arm.armId = arm->id();
            state.arm.armName = arm->name();
            state.jointValues = arm->jointValues();
            publishMessage(
                RobotMessageTopics::armTopic(state.arm.armId, RobotMessageTopics::ArmJointsEdited()),
                RobotPropertyPayload::make(RobotPropertyPageIds::ArmBasic, state));
        });
    connect(this, &RobotModelViewerModule::programPlayRequested, this, [this]() {
        publishMessage(RobotMessageTopics::ProgramPlay(), RobotPropertyPayload::make(RobotPropertyPageIds::Empty, QString()));
    });
    connect(this, &RobotModelViewerModule::programPauseRequested, this, [this]() {
        publishMessage(RobotMessageTopics::ProgramPause(), RobotPropertyPayload::make(RobotPropertyPageIds::Empty, QString()));
    });
    connect(this, &RobotModelViewerModule::programStopRequested, this, [this]() {
        publishMessage(RobotMessageTopics::ProgramStop(), RobotPropertyPayload::make(RobotPropertyPageIds::Empty, QString()));
    });
    connect(this, &RobotModelViewerModule::programPlaybackSpeedChanged, this, [this](double speed) {
        publishMessage(RobotMessageTopics::ProgramSpeed(), RobotPropertyPayload::make(RobotPropertyPageIds::Empty, speed));
    });

    // 数据管理器面板由本模块持有，其设备操作转成总线消息供设备库消费。
    if (dataManagerWidget_)
    {
        connect(dataManagerWidget_, &RobotDataManagerWidget::deviceObjectActivated, this,
            [this](const QString& objectId) {
                publishMessage(
                    RobotMessageTopics::DataDeviceActivated(),
                    RobotPropertyPayload::make(RobotPropertyPageIds::Empty, objectId));
            });
        connect(dataManagerWidget_, &RobotDataManagerWidget::deviceObjectDeleteRequested, this,
            [this](const QString& objectId) {
                publishMessage(
                    RobotMessageTopics::DataDeviceDeleteRequested(),
                    RobotPropertyPayload::make(RobotPropertyPageIds::Empty, objectId));
            });
    }
}

void RobotModelViewerModule::setDataManager(RobotDataManager* manager)
{
    dataManager_ = manager;
    if (dataManagerWidget_)
    {
        dataManagerWidget_->setDataManager(manager);
    }
    if (trajectoryPlanningPanel_)
    {
        trajectoryPlanningPanel_->setDataManager(manager);
    }
    if (osgViewer_)
    {
        osgViewer_->setDataManager(manager);
    }

    if (dataManager_ && osgViewer_)
    {
        RobotWorldFloorGridParams floorParams = osgViewer_->worldFloorGridParams();
        const RobotDataObject existingFloor = dataManager_->objectById(kRobotWorldFloorGridObjectId());
        if (existingFloor.isValid())
        {
            floorParams = RobotWorldFloorGridParams::fromMetadata(existingFloor.metadata);
            osgViewer_->setWorldFloorGridParams(floorParams);
        }

        upsertDataObject(
            dataManager_,
            kRobotWorldFloorGridObjectId(),
            RobotDataSide::Backend,
            RobotDataKind::SceneObject,
            tr("世界地板网格"),
            QString::fromLatin1(kDataBackendSceneId),
            QString(),
            floorParams.toMetadata());
    }

    refreshSceneObjects();
}

void RobotModelViewerModule::setDeviceRegistry(RobotDeviceRegistry* registry)
{
    deviceRegistry_ = registry;
    if (osgViewer_)
    {
        osgViewer_->setDeviceRegistry(registry);
    }
}

void RobotModelViewerModule::setActiveFrameSetProvider(std::function<RobotArmFrameSet()> provider)
{
    activeFrameSetProvider_ = std::move(provider);
    if (!osgViewer_)
    {
        return;
    }
    osgViewer_->setActiveFrameSetProvider(activeFrameSetProvider_);
}

Pose6d RobotModelViewerModule::activeTcpPoseInBase(
    const std::shared_ptr<RobotArmDevice>& arm) const
{
    if (!arm)
    {
        return Pose6d{};
    }
    const RobotArmFrameSet frameSet =
        activeFrameSetProvider_ ? activeFrameSetProvider_() : RobotArmFrameSet::createDefault();
    return RobotArmFrameKinematics::activeToolTcpInBase(arm->endEffectorPose(), frameSet);
}

void RobotModelViewerModule::updateArmSimulationPose(
    const std::shared_ptr<RobotArmDevice>& arm,
    const RobotArmFrameSet& frameSet)
{
    if (!arm)
    {
        return;
    }
    updateArmDevice(arm);
    syncArmFrameAxes(arm->id(), arm, frameSet);
    RobotArmBasicEndEffectorUpdate update;
    update.poseMeters = RobotArmFrameKinematics::activeToolTcpInBase(arm->endEffectorPose(), frameSet);
    updatePropertySelection(RobotPropertyPayload::make(RobotPropertyPageIds::ArmBasic, update));
}

void RobotModelViewerModule::refreshArmFrameOverlays(const std::shared_ptr<RobotArmDevice>& arm)
{
    if (!arm)
    {
        return;
    }
    const RobotArmFrameSet frameSet =
        activeFrameSetProvider_ ? activeFrameSetProvider_() : RobotArmFrameSet::createDefault();
    syncArmFrameAxes(arm->id(), arm, frameSet);
    RobotArmBasicEndEffectorUpdate update;
    update.poseMeters = RobotArmFrameKinematics::activeToolTcpInBase(arm->endEffectorPose(), frameSet);
    updatePropertySelection(RobotPropertyPayload::make(RobotPropertyPageIds::ArmBasic, update));
}

void RobotModelViewerModule::activate()
{
    viewportActive_ = true;
    applyViewportDisplayMode();
    if (escClearSelectionShortcut_)
    {
        escClearSelectionShortcut_->setEnabled(true);
    }
    refreshSceneObjects();
}

void RobotModelViewerModule::deactivate()
{
    viewportActive_ = false;
    if (escClearSelectionShortcut_)
    {
        escClearSelectionShortcut_->setEnabled(false);
    }
    if (osgViewer_)
    {
        osgViewer_->setActive(false);
    }
    if (modelPropertiesPanel_)
    {
        modelPropertiesPanel_->clearSelection();
    }
}

void RobotModelViewerModule::applyThemeToModule()
{
    applyViewportPageTheme();
    if (osgViewer_)
    {
        osgViewer_->applyTheme();
    }
}

void RobotModelViewerModule::applyViewportPageTheme()
{
    const RobotAppTheme::ThemeColors colors = RobotAppTheme::colorsFor(RobotAppTheme::currentTheme());
    if (viewportCentralPage_)
    {
        QPalette palette = viewportCentralPage_->palette();
        palette.setColor(QPalette::Window, QColor(colors.surface));
        viewportCentralPage_->setPalette(palette);
    }
    if (viewportModeLabel_)
    {
        viewportModeLabel_->setStyleSheet(
            QStringLiteral("color: %1; background: transparent;").arg(colors.mutedText));
    }
    if (embeddedImagePreview_)
    {
        QPalette palette = embeddedImagePreview_->palette();
        palette.setColor(QPalette::Window, QColor(colors.surface));
        embeddedImagePreview_->setPalette(palette);
        embeddedImagePreview_->setAutoFillBackground(true);
    }
}

void RobotModelViewerModule::applyAppSettingsToModule()
{
    if (osgViewer_)
    {
        osgViewer_->setSceneLightingEnabled(RobotAppSettings::instance().sceneLightingEnabled());
    }
    refreshSceneObjects();
}

void RobotModelViewerModule::importPointCloud()
{
    const QString filePath = QFileDialog::getOpenFileName(
        this, tr("导入点云"), QString(), tr("PLY 文件 (*.ply);;所有文件 (*.*)"));
    if (filePath.isEmpty())
    {
        return;
    }

    RobotImportProgressDialog progress(this, tr("导入点云"));
    progress.setStage(0, 3, tr("正在读取点云文件…\n%1").arg(QFileInfo(filePath).fileName()));

    RobotColoredPointCloud cloud;
    QString loadError;
    QString unitMessage;
    if (!RobotPlyPointCloudLoader::load(filePath, cloud, loadError, true, &unitMessage))
    {
        progress.finish();
        QMessageBox::warning(
            this,
            tr("导入失败"),
            loadError.isEmpty() ? tr("无法加载点云:\n%1").arg(filePath) : loadError);
        return;
    }

    progress.setStage(1, 3, tr("正在创建点云对象…（%1 点）").arg(cloud.pointCount()));
    const QString objectId = QUuid::createUuid().toString(QUuid::WithoutBraces);
    const auto model = robotCreatePointCloudModel(
        objectId,
        QFileInfo(filePath).fileName(),
        filePath,
        cloud);
    if (!model)
    {
        progress.finish();
        QMessageBox::warning(this, tr("导入失败"), tr("无法创建点云对象"));
        return;
    }

    progress.setStage(2, 3, tr("正在显示到三维场景…"));
    QString displayError;
    if (!showPointCloudModel(model, &displayError))
    {
        progress.finish();
        QMessageBox::warning(
            this,
            tr("导入失败"),
            displayError.isEmpty() ? tr("无法显示点云:\n%1").arg(filePath) : displayError);
        return;
    }

    progress.finish();
    if (!unitMessage.isEmpty())
    {
        RV_LOG_INFO(unitMessage);
    }
    RV_LOG_INFO(tr("已导入点云: %1（%2 点）").arg(model->name()).arg(cloud.pointCount()));
    updateStatus(tr("已导入点云: %1").arg(model->name()));
    notifyDirty();
}

namespace
{
    void appendPointCloud(RobotColoredPointCloud& target, const RobotColoredPointCloud& source)
    {
        target.append(source);
    }
}

void RobotModelViewerModule::exportPointCloud()
{
    if (!dataManager_)
    {
        QMessageBox::warning(this, tr("导出失败"), tr("数据管理器未就绪"));
        return;
    }

    RobotColoredPointCloud exportCloud;
    QString suggestedName = tr("point_cloud.ply");

    if (osgViewer_)
    {
        const QString selectedId = osgViewer_->selectedModelId();
        if (!selectedId.isEmpty())
        {
            if (const auto selectedScene = dataManager_->pointCloudModel(selectedId))
            {
                if (const auto selectedModel =
                        std::dynamic_pointer_cast<RobotPointCloudModel>(selectedScene))
                {
                    exportCloud = selectedModel->cloud();
                    suggestedName = selectedModel->name();
                    if (!suggestedName.endsWith(QStringLiteral(".ply"), Qt::CaseInsensitive))
                    {
                        suggestedName += QStringLiteral(".ply");
                    }
                }
            }
        }
    }

    if (exportCloud.empty())
    {
        for (const std::shared_ptr<RobotSceneModel>& model : dataManager_->sceneModels())
        {
            const auto pointCloudModel = std::dynamic_pointer_cast<RobotPointCloudModel>(model);
            if (!pointCloudModel || pointCloudModel->cloud().empty())
            {
                continue;
            }
            appendPointCloud(exportCloud, pointCloudModel->cloud());
        }
    }

    if (exportCloud.empty())
    {
        QMessageBox::information(
            this,
            tr("导出点云"),
            tr("当前场景中没有可导出的点云。请先导入点云或运行 YOLO 推理生成点云。"));
        return;
    }

    QString defaultPath = suggestedName;
    const QString filePath = QFileDialog::getSaveFileName(
        this,
        tr("导出点云"),
        defaultPath,
        tr("PLY 点云 (*.ply);;所有文件 (*.*)"));
    if (filePath.isEmpty())
    {
        return;
    }

    QString savePath = filePath;
    if (!savePath.endsWith(QStringLiteral(".ply"), Qt::CaseInsensitive))
    {
        savePath += QStringLiteral(".ply");
    }

    QString saveError;
    if (!RobotPlyPointCloudWriter::save(savePath, exportCloud, saveError))
    {
        QMessageBox::warning(
            this,
            tr("导出失败"),
            saveError.isEmpty() ? tr("无法保存点云:\n%1").arg(savePath) : saveError);
        RV_LOG_ERROR(saveError.isEmpty() ? tr("点云导出失败") : saveError);
        return;
    }

    RV_LOG_INFO(tr("已导出点云: %1（%2 点）").arg(savePath).arg(exportCloud.pointCount()));
    updateStatus(tr("已导出点云: %1（%2 点）").arg(QFileInfo(savePath).fileName()).arg(exportCloud.pointCount()));
}

bool RobotModelViewerModule::showPointCloudModel(
    const std::shared_ptr<RobotPointCloudModel>& model,
    QString* errorMessage)
{
    if (!model || model->cloud().empty() || !osgViewer_)
    {
        if (errorMessage)
        {
            *errorMessage = tr("点云对象无效");
        }
        return false;
    }

    std::shared_ptr<RobotPointCloudModel> storedModel = model;
    QString objectId = model->id();
    QString displayName = model->name();

    if (dataManager_)
    {
        objectId = dataManager_->registerPointCloudModel(
            storedModel,
            QString::fromLatin1(kDataBackendSceneId),
            true);
        storedModel = std::dynamic_pointer_cast<RobotPointCloudModel>(
            dataManager_->pointCloudModel(objectId));
        if (!storedModel)
        {
            if (errorMessage)
            {
                *errorMessage = tr("点云注册到数据管理器失败");
            }
            return false;
        }
        displayName = storedModel->name();
    }

    removePointCloudDisplayNodes(osgViewer_, dataManager_, objectId);

    RobotOsgModelLoadOptions options;
    options.modelId = objectId;
    options.displayName = displayName;
    options.sourcePath = storedModel->sourcePath();
    options.kind = RobotOsgModelKind::PointCloud;
    options.vertexCount = storedModel->cloud().pointCount();
    options.skipContentCentering = true;
    options.hasInitialPosition = true;

    if (!osgViewer_->displayColoredPointCloud(storedModel->cloud(), options))
    {
        if (dataManager_ && !objectId.isEmpty())
        {
            dataManager_->removeSceneModel(objectId);
        }
        if (errorMessage)
        {
            *errorMessage = tr("点云显示失败");
        }
        return false;
    }

    refreshSceneObjects();
    return true;
}

void RobotModelViewerModule::displayPointCloudById(const QString& modelId)
{
    if (modelId.isEmpty() || !dataManager_)
    {
        return;
    }

    const std::shared_ptr<RobotPointCloudModel> model =
        std::dynamic_pointer_cast<RobotPointCloudModel>(dataManager_->pointCloudModel(modelId));
    displayPointCloudModel(model);
}

void RobotModelViewerModule::displayPointCloudModel(const std::shared_ptr<RobotPointCloudModel>& model)
{
    if (!model || model->cloud().empty())
    {
        return;
    }

    QString displayError;
    if (!showPointCloudModel(model, &displayError))
    {
        RV_LOG_ERROR(displayError.isEmpty() ? tr("YOLO 点云显示失败") : displayError);
        updateStatus(displayError.isEmpty() ? tr("YOLO 点云显示失败") : displayError);
        return;
    }

    setViewportDisplayMode(ViewportDisplayMode::Both);
    if (osgViewer_)
    {
        osgViewer_->setActive(true);
    }

    RV_LOG_INFO(tr("已显示点云: %1 (%2 点)")
        .arg(model->name())
        .arg(model->cloud().pointCount()));
    updateStatus(tr("已显示点云: %1（%2 点）")
        .arg(model->name())
        .arg(model->cloud().pointCount()));
    refreshTrajectoryPlanningCloudList();
    notifyDirty();
}

void RobotModelViewerModule::refreshTrajectoryPlanningCloudList()
{
    if (trajectoryPlanningPanel_)
    {
        trajectoryPlanningPanel_->refreshPointCloudList();
    }
}

bool RobotModelViewerModule::refreshDisplayedPointCloud(
    const std::shared_ptr<RobotPointCloudModel>& model,
    int blockIndex,
    QString* errorMessage)
{
    if (!model || !osgViewer_)
    {
        if (errorMessage)
        {
            *errorMessage = tr("点云对象无效");
        }
        return false;
    }

    RobotColoredPointCloud* cloud = model->resolveCloud(blockIndex);
    if (!cloud || cloud->empty())
    {
        if (errorMessage)
        {
            *errorMessage = tr("点云无效或为空");
        }
        return false;
    }

    RobotOsgModelLoadOptions options;
    options.sourcePath = model->sourcePath();
    options.kind = RobotOsgModelKind::PointCloud;
    options.vertexCount = cloud->pointCount();
    options.skipAutoFrame = true;

    if (blockIndex < 0)
    {
        // 整体点云：重建主显示（含法向）。
        removePointCloudDisplayNodes(osgViewer_, dataManager_, model->id());
        options.modelId = model->id();
        options.displayName = model->name();
        options.skipContentCentering = true;
        options.hasInitialPosition = true;
    }
    else
    {
        // 特征块法向：绝不删除原 YOLO 主点云，仅叠加/更新特征可视化层。
        if (!hasOsgModelId(osgViewer_, model->id()) && !model->cloud().empty())
        {
            RobotOsgModelLoadOptions mainOptions;
            mainOptions.modelId = model->id();
            mainOptions.displayName = model->name();
            mainOptions.sourcePath = model->sourcePath();
            mainOptions.kind = RobotOsgModelKind::PointCloud;
            mainOptions.vertexCount = model->cloud().pointCount();
            mainOptions.skipAutoFrame = true;
            mainOptions.skipContentCentering = true;
            mainOptions.hasInitialPosition = true;
            if (!osgViewer_->displayColoredPointCloud(model->cloud(), mainOptions))
            {
                if (errorMessage)
                {
                    *errorMessage = tr("恢复原 YOLO 点云显示失败");
                }
                return false;
            }
        }

        const QString overlayId = featureNormalOverlayId(model->id(), blockIndex);
        osgViewer_->removeModelById(overlayId);
        // 清理旧版错误占用主 id 的特征显示残留。
        osgViewer_->removeModelById(
            QStringLiteral("%1_block_%2").arg(model->id()).arg(blockIndex));

        options.modelId = overlayId;
        options.displayName = tr("%1 / 特征块 %2（法向）")
            .arg(model->name())
            .arg(blockIndex + 1);
        options.skipContentCentering = true;
        options.hasInitialPosition = true;
        options.hasInitialRotation = true;
        // 与主 YOLO 点云保持同一位姿，避免被场景偏移拆开。
        const QList<RobotOsgModelInfo> sceneModels = osgViewer_->sceneModels();
        for (const RobotOsgModelInfo& info : sceneModels)
        {
            if (info.id != model->id())
            {
                continue;
            }
            options.initialPositionX = info.positionX;
            options.initialPositionY = info.positionY;
            options.initialPositionZ = info.positionZ;
            options.initialRotationX = info.rotationX;
            options.initialRotationY = info.rotationY;
            options.initialRotationZ = info.rotationZ;
            break;
        }
    }

    if (!osgViewer_->displayColoredPointCloud(*cloud, options))
    {
        if (errorMessage)
        {
            *errorMessage = tr("点云刷新显示失败");
        }
        return false;
    }
    return true;
}

void RobotModelViewerModule::onComputeNormalsRequested(
    const QString& cloudModelId,
    int blockIndex,
    const RobotPointCloudNormalEstimateParams& params)
{
    if (!dataManager_ || cloudModelId.isEmpty())
    {
        updateStatus(tr("法向估计失败：数据管理器未就绪"));
        return;
    }

    auto model = std::dynamic_pointer_cast<RobotPointCloudModel>(
        dataManager_->pointCloudModel(cloudModelId));
    if (!model)
    {
        updateStatus(tr("法向估计失败：找不到点云模型"));
        return;
    }

    RobotColoredPointCloud* cloud = model->resolveCloud(blockIndex);
    if (!cloud || cloud->empty())
    {
        updateStatus(tr("法向估计失败：点云无效或为空"));
        return;
    }

    const RobotPointCloudNormalEstimateResult result =
        RobotPointCloudNormalEstimator::estimate(*cloud, params);
    if (!result.success)
    {
        updateStatus(result.message);
        RV_LOG_WARN(result.message);
        return;
    }

    QString displayError;
    if (!refreshDisplayedPointCloud(model, blockIndex, &displayError))
    {
        updateStatus(displayError.isEmpty() ? tr("法向已计算，但刷新显示失败") : displayError);
        RV_LOG_WARN(displayError);
    }
    else
    {
        updateStatus(result.message);
    }
    RV_LOG_INFO(result.message);
    refreshTrajectoryPlanningCloudList();
}

void RobotModelViewerModule::onComputeFeatureHeightRequested(
    const QString& cloudModelId,
    int blockIndex,
    const RobotFeatureRelativeHeightParams& params)
{
    if (!dataManager_ || cloudModelId.isEmpty() || blockIndex < 0)
    {
        updateStatus(tr("高度计算失败：请选择特征块"));
        return;
    }

    auto model = std::dynamic_pointer_cast<RobotPointCloudModel>(
        dataManager_->pointCloudModel(cloudModelId));
    if (!model)
    {
        updateStatus(tr("高度计算失败：找不到点云模型"));
        return;
    }

    const auto& blocks = model->featureBlocks();
    if (static_cast<size_t>(blockIndex) >= blocks.size())
    {
        updateStatus(tr("高度计算失败：特征块无效"));
        return;
    }

    const RobotPointCloudFeatureBlock& block = blocks[static_cast<size_t>(blockIndex)];
    const RobotFeatureRelativeHeightResult result =
        RobotFeatureRelativeHeightEstimator::estimate(model->cloud(), block.cloud, params);
    if (!result.success)
    {
        if (trajectoryPlanningPanel_)
        {
            trajectoryPlanningPanel_->setFeatureHeightResultText(result.message);
        }
        updateStatus(result.message);
        RV_LOG_WARN(result.message);
        return;
    }

    model->setFeatureBlockRelativeHeight(
        blockIndex,
        result.relativeHeightMeters,
        result.featureDepthMeters,
        result.bodyDepthMeters);

    if (trajectoryPlanningPanel_)
    {
        trajectoryPlanningPanel_->setFeatureHeightResultText(result.message);
        trajectoryPlanningPanel_->refreshPointCloudList();
    }
    updateStatus(result.message);
    RV_LOG_INFO(result.message);
    notifyDirty();
}

void RobotModelViewerModule::onExportFeatureCloudRequested(
    const QString& cloudModelId,
    int blockIndex)
{
    if (!dataManager_ || cloudModelId.isEmpty() || blockIndex < 0)
    {
        updateStatus(tr("导出失败：请选择特征块"));
        return;
    }

    auto model = std::dynamic_pointer_cast<RobotPointCloudModel>(
        dataManager_->pointCloudModel(cloudModelId));
    if (!model)
    {
        updateStatus(tr("导出失败：找不到点云模型"));
        return;
    }

    const auto& blocks = model->featureBlocks();
    if (static_cast<size_t>(blockIndex) >= blocks.size())
    {
        updateStatus(tr("导出失败：特征块无效"));
        return;
    }

    const RobotPointCloudFeatureBlock& block = blocks[static_cast<size_t>(blockIndex)];
    if (block.cloud.empty())
    {
        QMessageBox::information(this, tr("导出特征点云"), tr("所选特征块点云为空。"));
        updateStatus(tr("导出失败：特征块点云为空"));
        return;
    }

    QString suggestedName = block.label.trimmed();
    if (suggestedName.isEmpty())
    {
        suggestedName = tr("feature_%1").arg(blockIndex + 1);
    }
    suggestedName.replace(QRegularExpression(QStringLiteral(R"([\\/:*?"<>|])")), QStringLiteral("_"));
    if (!suggestedName.endsWith(QStringLiteral(".ply"), Qt::CaseInsensitive))
    {
        suggestedName += QStringLiteral(".ply");
    }

    const QString filePath = QFileDialog::getSaveFileName(
        this,
        tr("导出特征点云"),
        suggestedName,
        tr("PLY 点云 (*.ply);;所有文件 (*.*)"));
    if (filePath.isEmpty())
    {
        return;
    }

    QString savePath = filePath;
    if (!savePath.endsWith(QStringLiteral(".ply"), Qt::CaseInsensitive))
    {
        savePath += QStringLiteral(".ply");
    }

    QString saveError;
    if (!RobotPlyPointCloudWriter::save(savePath, block.cloud, saveError))
    {
        QMessageBox::warning(
            this,
            tr("导出失败"),
            saveError.isEmpty() ? tr("无法保存点云:\n%1").arg(savePath) : saveError);
        RV_LOG_ERROR(saveError.isEmpty() ? tr("特征点云导出失败") : saveError);
        updateStatus(tr("导出失败"));
        return;
    }

    const QString message = tr("已导出特征点云: %1（%2 点）")
        .arg(QFileInfo(savePath).fileName())
        .arg(block.cloud.pointCount());
    RV_LOG_INFO(tr("已导出特征点云: %1（%2 点）").arg(savePath).arg(block.cloud.pointCount()));
    updateStatus(message);
}

void RobotModelViewerModule::onFeatureSightLinesRequested(
    const QString& cloudModelId,
    int blockIndex,
    bool enabled)
{
    if (!osgViewer_)
    {
        return;
    }

    clearAllFeatureSightOverlays(osgViewer_);
    if (!enabled || cloudModelId.isEmpty() || blockIndex < 0 || !dataManager_)
    {
        return;
    }

    auto model = std::dynamic_pointer_cast<RobotPointCloudModel>(
        dataManager_->pointCloudModel(cloudModelId));
    if (!model)
    {
        updateStatus(tr("视线显示失败：找不到点云模型"));
        return;
    }

    const auto& blocks = model->featureBlocks();
    if (static_cast<size_t>(blockIndex) >= blocks.size())
    {
        updateStatus(tr("视线显示失败：特征块无效"));
        return;
    }

    const RobotPointCloudFeatureBlock& block = blocks[static_cast<size_t>(blockIndex)];
    if (block.cloud.empty())
    {
        updateStatus(tr("视线显示失败：特征块点云为空"));
        return;
    }

    osg::ref_ptr<osg::Node> sightNode = buildOsgNodeFromCameraSightLines(block.cloud);
    if (!sightNode)
    {
        updateStatus(tr("视线显示失败：无法构建视线几何"));
        return;
    }

    const QString overlayId = featureSightOverlayId(cloudModelId);
    RobotOsgModelLoadOptions options;
    options.modelId = overlayId;
    options.displayName = tr("%1 / 特征视线").arg(model->name());
    options.sourcePath = model->sourcePath();
    options.kind = RobotOsgModelKind::Unknown;
    options.skipContentCentering = true;
    options.skipAutoFrame = true;
    options.hasInitialPosition = true;
    options.hasInitialRotation = true;

    const QList<RobotOsgModelInfo> sceneModels = osgViewer_->sceneModels();
    for (const RobotOsgModelInfo& info : sceneModels)
    {
        if (info.id != model->id())
        {
            continue;
        }
        options.initialPositionX = info.positionX;
        options.initialPositionY = info.positionY;
        options.initialPositionZ = info.positionZ;
        options.initialRotationX = info.rotationX;
        options.initialRotationY = info.rotationY;
        options.initialRotationZ = info.rotationZ;
        break;
    }

    if (!osgViewer_->displayModel(sightNode.get(), options))
    {
        updateStatus(tr("视线显示失败"));
        RV_LOG_WARN(tr("特征视线显示失败: %1").arg(overlayId));
        return;
    }

    updateStatus(
        tr("已显示特征视线：%1（抽样最多 400 条，相机原点→特征点）")
            .arg(block.label));
}

void RobotModelViewerModule::clearPointCloudModels()
{
    if (!osgViewer_)
    {
        return;
    }

    clearAllFeatureSightOverlays(osgViewer_);

    QStringList idsToRemove;
    if (dataManager_)
    {
        for (const std::shared_ptr<RobotSceneModel>& model : dataManager_->sceneModels())
        {
            if (model && model->kind() == RobotSceneModelKind::PointCloud)
            {
                idsToRemove.push_back(model->id());
            }
        }
    }

    if (idsToRemove.isEmpty())
    {
        return;
    }

    for (const QString& objectId : idsToRemove)
    {
        osgViewer_->removeModelById(objectId);
        if (dataManager_)
        {
            dataManager_->removeSceneModel(objectId);
        }
    }

    refreshSceneObjects();
    RV_LOG_INFO(tr("推理前已清理 %1 个点云").arg(idsToRemove.size()));
    notifyDirty();
}

void RobotModelViewerModule::displayArmDevice(const std::shared_ptr<RobotArmDevice>& arm)
{
    if (!arm || !osgViewer_)
    {
        RV_LOG_WARN(QStringLiteral("[ArmDiag] displayArmDevice 跳过: arm 或 osgViewer 无效"));
        return;
    }

    RV_LOG_INFO(QStringLiteral("[ArmDiag] ModelViewerModule::displayArmDevice 触发"));
    setViewportDisplayMode(ViewportDisplayMode::Osg);
    osgViewer_->setActive(true);
    if (!osgViewer_->displayArticulatedArm(arm))
    {
        RV_LOG_ERROR(tr("机械臂显示失败: %1").arg(arm->name()));
        updateStatus(tr("机械臂显示失败"));
        return;
    }

    RV_LOG_INFO(tr("已显示机械臂: %1").arg(arm->name()));
    updateStatus(tr("已显示机械臂: %1").arg(arm->name()));
}

void RobotModelViewerModule::updateArmDevice(const std::shared_ptr<RobotArmDevice>& arm)
{
    if (!arm || !osgViewer_)
    {
        return;
    }
    osgViewer_->updateArticulatedArm(arm);
}

void RobotModelViewerModule::setProgramTrajectoryRecording(bool enabled)
{
    if (osgViewer_)
    {
        osgViewer_->setEeTrajectoryRecording(enabled);
    }
}

void RobotModelViewerModule::clearProgramTrajectory()
{
    if (osgViewer_)
    {
        osgViewer_->clearEeTrajectory();
    }
}

void RobotModelViewerModule::removeArmDevice(const QString& deviceId)
{
    if (deviceId.isEmpty() || !osgViewer_)
    {
        return;
    }

    if (osgViewer_->removeArticulatedArm(deviceId))
    {
        refreshSceneObjects();
        RV_LOG_INFO(tr("已从三维视口移除机械臂"));
    }
}

void RobotModelViewerModule::displayPoseWaypoint(
    const QString& id,
    const QString& name,
    const Pose6d& poseMeters,
    const QString& armId)
{
    if (id.isEmpty() || !osgViewer_)
    {
        return;
    }

    setViewportDisplayMode(ViewportDisplayMode::Osg);
    osgViewer_->setActive(true);
    if (!osgViewer_->displayPoseWaypoint(id, name, poseMeters, armId))
    {
        RV_LOG_ERROR(tr("点位显示失败: %1").arg(name));
        return;
    }
    refreshSceneObjects();
    osgViewer_->selectModelById(id);
}

void RobotModelViewerModule::setPolishingPathPreview(const std::vector<Pose6d>& posesMeters)
{
    if (!osgViewer_)
    {
        return;
    }
    setViewportDisplayMode(ViewportDisplayMode::Osg);
    osgViewer_->setActive(true);
    osgViewer_->setPolishingPathPreview(posesMeters);
}

void RobotModelViewerModule::clearPolishingPathPreview()
{
    if (!osgViewer_)
    {
        return;
    }
    osgViewer_->setPolishingPathPreview({});
}

void RobotModelViewerModule::setCadFeaturePickMode(int pickKind, const QString& modelId, bool continuous)
{
    if (!osgViewer_)
    {
        return;
    }
    setViewportDisplayMode(ViewportDisplayMode::Osg);
    osgViewer_->setActive(true);
    osgViewer_->setCadFeaturePickMode(pickKind, modelId, continuous);
}

void RobotModelViewerModule::removePoseWaypoint(const QString& id)
{
    if (id.isEmpty() || !osgViewer_)
    {
        return;
    }

    if (osgViewer_->removePoseWaypoint(id))
    {
        refreshSceneObjects();
    }
}

void RobotModelViewerModule::applyWorldFloorGridParams(const RobotWorldFloorGridParams& params)
{
    if (osgViewer_)
    {
        osgViewer_->setWorldFloorGridParams(params);
    }
    if (dataManager_)
    {
        RobotDataObject object = dataManager_->objectById(kRobotWorldFloorGridObjectId());
        if (object.isValid())
        {
            object.metadata = params.toMetadata();
            dataManager_->upsertObject(object);
        }
    }
    notifyDirty();
}

void RobotModelViewerModule::showPropertySelection(const RobotPropertyPayload& payload)
{
    if (!modelPropertiesPanel_)
    {
        return;
    }
    if (payload.pageId() != RobotPropertyPageIds::CadModel &&
        payload.pageId() != RobotPropertyPageIds::PoseWaypoint &&
        osgViewer_)
    {
        osgViewer_->clearSelection();
    }
    modelPropertiesPanel_->showSelection(payload);
}

void RobotModelViewerModule::updatePropertySelection(const RobotPropertyPayload& payload)
{
    if (modelPropertiesPanel_)
    {
        modelPropertiesPanel_->updateSelection(payload);
    }
}

void RobotModelViewerModule::selectPoseWaypoint(const QString& id)
{
    if (id.isEmpty() || !osgViewer_)
    {
        return;
    }
    osgViewer_->setActive(true);
    osgViewer_->selectModelById(id);
}

void RobotModelViewerModule::syncArmFrameAxes(
    const QString& armId,
    const std::shared_ptr<RobotArmDevice>& arm,
    const RobotArmFrameSet& frameSet)
{
    if (!osgViewer_ || armId.isEmpty())
    {
        return;
    }
    const Pose6d flangeInBase = arm ? arm->endEffectorPose() : Pose6d{};
    QSet<QString> desiredVisibleIds;
    QStringList newAxisIds;

    for (const RobotArmFrameEntry& entry : frameSet.entries())
    {
        const QString axisId = entry.sceneObjectId.isEmpty()
            ? QStringLiteral("frame-axis-%1-%2").arg(armId, entry.id)
            : entry.sceneObjectId;

        if (!entry.visibleInViewport)
        {
            if (armFrameAxisIds_.value(armId).contains(axisId))
            {
                osgViewer_->removePoseWaypoint(axisId);
            }
            continue;
        }

        desiredVisibleIds.insert(axisId);
        const Pose6d axisPose =
            RobotArmFrameKinematics::frameAxisPoseInBase(entry, flangeInBase);
        const QString label = QStringLiteral("%1 (%2%3)")
                                  .arg(entry.name)
                                  .arg(entry.kind == RobotArmFrameKind::User ? QStringLiteral("UF")
                                                                             : QStringLiteral("UT"))
                                  .arg(entry.controllerIndex);
        if (!osgViewer_->updatePoseWaypointPose(axisId, axisPose, armId))
        {
            osgViewer_->displayPoseWaypoint(axisId, label, axisPose, armId);
        }
        newAxisIds.append(axisId);
    }

    for (const QString& oldId : armFrameAxisIds_.value(armId))
    {
        if (!desiredVisibleIds.contains(oldId))
        {
            osgViewer_->removePoseWaypoint(oldId);
        }
    }
    armFrameAxisIds_.insert(armId, newAxisIds);
}

void RobotModelViewerModule::clearArmFrameAxes(const QString& armId)
{
    if (!osgViewer_ || armId.isEmpty())
    {
        return;
    }
    for (const QString& id : armFrameAxisIds_.value(armId))
    {
        osgViewer_->removePoseWaypoint(id);
    }
    armFrameAxisIds_.remove(armId);
}

void RobotModelViewerModule::importCadModel()
{
    const QString filter = QString::fromStdString(RobotOcctModelImporter::supportedFormatsFilter());
    const QString filePath = QFileDialog::getOpenFileName(
        this,
        tr("导入 CAD 模型"),
        RobotAppPaths::cadModelImportDir(),
        filter);
    if (filePath.isEmpty())
    {
        return;
    }

    RobotImportProgressDialog progress(this, tr("导入 CAD 模型"));
    progress.setStage(0, 4, tr("正在读取 CAD 文件…\n%1").arg(QFileInfo(filePath).fileName()));

    RobotOcctMeshData mesh;
    TopoDS_Shape shape;
    bool hasBrepSolid = false;
    std::string errorMessage;
    if (!RobotOcctModelImporter::importCadWithSolid(
            filePath.toStdString(), mesh, shape, hasBrepSolid, errorMessage))
    {
        progress.finish();
        QMessageBox::warning(
            this,
            tr("导入失败"),
            tr("无法导入 CAD 模型:\n%1\n\n%2")
                .arg(filePath, QString::fromUtf8(errorMessage.c_str())));
        RV_LOG_ERROR(tr("CAD 模型导入失败: %1 - %2")
            .arg(filePath, QString::fromUtf8(errorMessage.c_str())));
        return;
    }

    progress.setStage(1, 4, tr("正在构建显示网格…"));
    osg::ref_ptr<osg::Node> sceneNode = buildOsgNodeFromOcctMesh(mesh);

    progress.setStage(2, 4, tr("正在注册场景对象…"));
    QString objectId;
    QString displayName = QFileInfo(filePath).fileName();
    if (dataManager_)
    {
        objectId = QUuid::createUuid().toString(QUuid::WithoutBraces);
        const auto backendModel = robotCreateSceneModel(
            RobotSceneModelKind::CadMesh,
            objectId,
            displayName,
            filePath,
            RobotBoundingBox3d(),
            static_cast<int>(mesh.vertices.size() / 3),
            static_cast<int>(mesh.indices.size() / 3));
        objectId = dataManager_->registerSceneModel(
            backendModel,
            QString::fromLatin1(kDataBackendSceneId),
            true);
        displayName = dataManager_->objectById(objectId).name;
    }

    RobotOsgModelLoadOptions options;
    options.modelId = objectId;
    options.displayName = displayName;
    options.sourcePath = filePath;
    options.kind = RobotOsgModelKind::CadMesh;
    options.vertexCount = static_cast<int>(mesh.vertices.size() / 3);
    options.triangleCount = static_cast<int>(mesh.indices.size() / 3);
    options.hasEditableSolid = hasBrepSolid;

    progress.setStage(3, 4, tr("正在显示到三维场景…"));
    if (!sceneNode || !osgViewer_->displayModel(sceneNode, options))
    {
        if (dataManager_ && !objectId.isEmpty())
        {
            dataManager_->removeSceneModel(objectId);
        }
        progress.finish();
        QMessageBox::warning(this, tr("导入失败"), tr("无法显示 CAD 模型:\n%1").arg(filePath));
        RV_LOG_ERROR(tr("CAD 模型显示失败: %1").arg(filePath));
        return;
    }

    // STL/OBJ 没有精确 B-Rep，把三角网格包成 OCCT 面一并入库，
    // 这样工程保存时所有 CAD 对象都能走同一条 BinTools 序列化通道。
    if (!hasBrepSolid)
    {
        std::string wrapError;
        RobotOcctShapeSerializer::shapeFromMesh(mesh, shape, wrapError);
    }
    if (!shape.IsNull() && !objectId.isEmpty())
    {
        occtWorkspace_.solidStore().registerSolid(
            objectId.toStdString(),
            shape,
            filePath.toStdString());
    }

    refreshSceneObjects();
    progress.finish();
    RV_LOG_INFO(tr("已导入 CAD 模型: %1 (顶点 %2, 三角面 %3)")
        .arg(displayName)
        .arg(mesh.vertices.size() / 3)
        .arg(mesh.indices.size() / 3));
    updateStatus(tr("已导入 CAD 模型: %1").arg(displayName));
    notifyDirty();
}

void RobotModelViewerModule::syncSceneModelsToBackend()
{
    refreshSceneObjects();
}

void RobotModelViewerModule::refreshSceneObjects()
{
    if (!dataManager_)
    {
        return;
    }

    const QList<RobotOsgModelInfo> models = osgViewer_ ? osgViewer_->sceneModels() : QList<RobotOsgModelInfo>();

    QVariantMap sceneMetadata;
    sceneMetadata.insert(QStringLiteral("对象数"), models.size());
    sceneMetadata.insert(RobotDataMetadataKey::allowsClearChildren(), true);
    upsertDataObject(
        dataManager_,
        QString::fromLatin1(kDataBackendSceneId),
        RobotDataSide::Backend,
        RobotDataKind::Collection,
        tr("场景对象"),
        RobotDataManager::backendRootObjectId(),
        QString(),
        sceneMetadata);

    QSet<QString> activeSceneIds;
    activeSceneIds.insert(kRobotWorldFloorGridObjectId());
    for (const RobotOsgModelInfo& model : models)
    {
        // 轨迹点挂在「机器人→程序」下，不进入「场景对象」集合。
        if (model.kind == RobotOsgModelKind::PoseWaypoint)
        {
            continue;
        }
        activeSceneIds.insert(model.id);
        syncBackendModelFromInfo(dataManager_, model);
    }

    // 确保世界地板网格始终挂在场景集合下。
    {
        RobotWorldFloorGridParams floorParams = osgViewer_ ? osgViewer_->worldFloorGridParams()
                                                          : RobotWorldFloorGridParams{};
        const RobotDataObject existingFloor = dataManager_->objectById(kRobotWorldFloorGridObjectId());
        if (existingFloor.isValid())
        {
            floorParams = RobotWorldFloorGridParams::fromMetadata(existingFloor.metadata);
            if (osgViewer_)
            {
                osgViewer_->setWorldFloorGridParams(floorParams);
            }
        }
        upsertDataObject(
            dataManager_,
            kRobotWorldFloorGridObjectId(),
            RobotDataSide::Backend,
            RobotDataKind::SceneObject,
            tr("世界地板网格"),
            QString::fromLatin1(kDataBackendSceneId),
            QString(),
            floorParams.toMetadata());
    }

    const QList<RobotDataObject> existingSceneObjects =
        dataManager_->childObjects(QString::fromLatin1(kDataBackendSceneId));
    for (const RobotDataObject& object : existingSceneObjects)
    {
        if (activeSceneIds.contains(object.id))
        {
            continue;
        }
        // 点云以数据管理器为权威。刷新显示时会短暂移除 OSG 节点并触发本函数，
        // 绝不能因此把点云数据对象删掉。
        const std::shared_ptr<RobotSceneModel> sceneModel = dataManager_->sceneModel(object.id);
        if (sceneModel && sceneModel->kind() == RobotSceneModelKind::PointCloud)
        {
            continue;
        }
        dataManager_->removeSceneModel(object.id);
    }
}

void RobotModelViewerModule::onSceneObjectActivated(const QString& objectId)
{
    if (!osgViewer_ || objectId.isEmpty())
    {
        return;
    }

    if (objectId == kRobotWorldFloorGridObjectId())
    {
        osgViewer_->clearSelection();
        if (modelPropertiesPanel_)
        {
            RobotWorldFloorGridParams params = osgViewer_->worldFloorGridParams();
            if (dataManager_)
            {
                const RobotDataObject floorObject = dataManager_->objectById(objectId);
                if (floorObject.isValid())
                {
                    params = RobotWorldFloorGridParams::fromMetadata(floorObject.metadata);
                    osgViewer_->setWorldFloorGridParams(params);
                }
            }
            showPropertySelection(RobotPropertyPayload::make(RobotPropertyPageIds::FloorGrid, params));
        }
        return;
    }

    osgViewer_->selectModelById(objectId);
}

void RobotModelViewerModule::onSceneObjectDeleteRequested(const QString& objectId)
{
    if (!osgViewer_ || objectId.isEmpty() || objectId == kRobotWorldFloorGridObjectId())
    {
        return;
    }

    // 点云删除时一并清掉特征法向叠加层；CAD 等走 removeModelById。
    removePointCloudDisplayNodes(osgViewer_, dataManager_, objectId);
    osgViewer_->removeModelById(objectId);
    if (dataManager_)
    {
        dataManager_->removeSceneModel(objectId);
    }
    refreshSceneObjects();
    refreshTrajectoryPlanningCloudList();
    notifyDirty();
}

void RobotModelViewerModule::onClearSceneRequested()
{
    if (!osgViewer_ || !osgViewer_->hasScene())
    {
        return;
    }

    osgViewer_->clearScene();
    if (dataManager_)
    {
        dataManager_->clearSceneModels(QString::fromLatin1(kDataBackendSceneId));
    }
    refreshSceneObjects();
    notifyDirty();
}

void RobotModelViewerModule::onViewportModelSelected(const RobotOsgModelInfo& info)
{
    if (!dataManagerWidget_ || !info.isValid())
    {
        return;
    }

    dataManagerWidget_->selectObject(info.id);
}

void RobotModelViewerModule::onViewportModelSelectionCleared()
{
    if (dataManagerWidget_)
    {
        dataManagerWidget_->clearSelection();
    }
    Q_EMIT viewportSelectionCleared();
}

void RobotModelViewerModule::onInstructionSelectionCleared()
{
    if (osgViewer_)
    {
        osgViewer_->clearSelection();
    }
    if (modelPropertiesPanel_)
    {
        modelPropertiesPanel_->clearSelection();
    }
}

void RobotModelViewerModule::updateStatus(const QString& message)
{
    RV_LOG_INFO(message);
    if (auto* mainWindow = qobject_cast<QMainWindow*>(window()))
    {
        mainWindow->statusBar()->showMessage(message, 5000);
    }
}

namespace
{
    constexpr const char* kProjectKindPointCloud = "pointCloud";
    constexpr const char* kProjectKindCadMesh = "cadMesh";

    bool isSceneOverlayId(const QString& id)
    {
        return id.contains(QStringLiteral("_featvis_")) || id.contains(QStringLiteral("_block_"));
    }

    QJsonObject boundsToJson(const RobotOsgModelInfo& info)
    {
        QJsonObject bounds;
        bounds.insert(QStringLiteral("minX"), info.boundsMinX);
        bounds.insert(QStringLiteral("minY"), info.boundsMinY);
        bounds.insert(QStringLiteral("minZ"), info.boundsMinZ);
        bounds.insert(QStringLiteral("maxX"), info.boundsMaxX);
        bounds.insert(QStringLiteral("maxY"), info.boundsMaxY);
        bounds.insert(QStringLiteral("maxZ"), info.boundsMaxZ);
        return bounds;
    }

    void applyPoseToLoadOptions(const Pose6d& pose, RobotOsgModelLoadOptions& options)
    {
        options.hasInitialPosition = true;
        options.initialPositionX = pose.x;
        options.initialPositionY = pose.y;
        options.initialPositionZ = pose.z;
        options.hasInitialRotation = true;
        options.initialRotationX = pose.rx;
        options.initialRotationY = pose.ry;
        options.initialRotationZ = pose.rz;
    }

    // 取模型当前的 OCCT 实体：优先用实体库中的（含用户编辑结果），
    // 缺失时回退到源文件重新导入。
    bool resolveShapeForSave(
        const RobotOcctSolidStore& solidStore,
        const RobotOsgModelInfo& info,
        TopoDS_Shape& shape,
        QString& errorMessage)
    {
        if (const RobotOcctEditableSolid* solid =
                solidStore.findSolid(info.id.toStdString()))
        {
            if (solid->isValid())
            {
                shape = solid->shape();
                return true;
            }
        }

        if (info.sourcePath.isEmpty())
        {
            errorMessage = QStringLiteral("模型 %1 既无 CAD 实体也无源文件").arg(info.name);
            return false;
        }

        RobotOcctMeshData mesh;
        TopoDS_Shape imported;
        bool hasBrepSolid = false;
        std::string importError;
        if (!RobotOcctModelImporter::importCadWithSolid(
                info.sourcePath.toStdString(), mesh, imported, hasBrepSolid, importError))
        {
            errorMessage = QStringLiteral("无法从源文件重建模型 %1：%2")
                               .arg(info.name, QString::fromUtf8(importError.c_str()));
            return false;
        }

        if (hasBrepSolid)
        {
            shape = imported;
            return true;
        }

        std::string wrapError;
        if (!RobotOcctShapeSerializer::shapeFromMesh(mesh, shape, wrapError))
        {
            errorMessage = QStringLiteral("模型 %1 网格转 BRep 失败：%2")
                               .arg(info.name, QString::fromUtf8(wrapError.c_str()));
            return false;
        }
        return true;
    }
}

bool RobotModelViewerModule::saveToProject(RobotJunProjectWriter& writer, QString& errorMessage)
{
    errorMessage.clear();
    refreshSceneObjects();

    QJsonArray modelsArray;
    const QList<RobotOsgModelInfo> models =
        osgViewer_ ? osgViewer_->sceneModels() : QList<RobotOsgModelInfo>();
    for (const RobotOsgModelInfo& info : models)
    {
        if (!info.isValid() || isSceneOverlayId(info.id))
        {
            continue;
        }
        if (info.kind != RobotOsgModelKind::PointCloud && info.kind != RobotOsgModelKind::CadMesh)
        {
            continue;
        }

        const Pose6d pose = poseFromModelInfo(info);
        QJsonObject entry;
        entry.insert(QStringLiteral("id"), info.id);
        entry.insert(QStringLiteral("name"), info.name);
        entry.insert(QStringLiteral("sourcePath"), info.sourcePath);
        entry.insert(QStringLiteral("pose"), robotJunPoseToJson(pose));
        entry.insert(QStringLiteral("bounds"), boundsToJson(info));
        entry.insert(QStringLiteral("vertexCount"), info.vertexCount);
        entry.insert(QStringLiteral("triangleCount"), info.triangleCount);
        entry.insert(QStringLiteral("hasEditableSolid"), info.hasEditableSolid);

        if (info.kind == RobotOsgModelKind::PointCloud)
        {
            const auto cloudModel = std::dynamic_pointer_cast<RobotPointCloudModel>(
                dataManager_ ? dataManager_->pointCloudModel(info.id) : nullptr);
            if (!cloudModel || cloudModel->cloud().empty())
            {
                RV_LOG_WARN(tr("保存工程：跳过空点云 %1").arg(info.name));
                continue;
            }

            QByteArray plyData;
            QString writeError;
            if (!RobotPlyPointCloudWriter::saveToData(cloudModel->cloud(), plyData, writeError))
            {
                errorMessage = tr("导出点云 %1 失败：%2").arg(info.name, writeError);
                return false;
            }

            const QString entryPath = RobotJun::geometryEntryForObject(info.id, QStringLiteral("ply"));
            if (!writer.putBlob(entryPath, plyData))
            {
                errorMessage = writer.errorString();
                return false;
            }
            entry.insert(QStringLiteral("kind"), QString::fromLatin1(kProjectKindPointCloud));
            entry.insert(QStringLiteral("geometry"), entryPath);
        }
        else
        {
            TopoDS_Shape shape;
            QString resolveError;
            if (!resolveShapeForSave(occtWorkspace_.solidStore(), info, shape, resolveError))
            {
                RV_LOG_WARN(tr("保存工程：%1").arg(resolveError));
                continue;
            }

            std::string shapeBytes;
            std::string shapeError;
            if (!RobotOcctShapeSerializer::writeShape(shape, shapeBytes, shapeError))
            {
                errorMessage = tr("序列化 CAD 模型 %1 失败：%2")
                                   .arg(info.name, QString::fromUtf8(shapeError.c_str()));
                return false;
            }

            const QString entryPath = RobotJun::geometryEntryForObject(info.id, QStringLiteral("brep"));
            if (!writer.putBlob(
                    entryPath,
                    QByteArray(shapeBytes.data(), static_cast<int>(shapeBytes.size()))))
            {
                errorMessage = writer.errorString();
                return false;
            }
            entry.insert(QStringLiteral("kind"), QString::fromLatin1(kProjectKindCadMesh));
            entry.insert(QStringLiteral("geometry"), entryPath);
        }

        modelsArray.append(entry);
    }

    QJsonObject sceneRoot;
    sceneRoot.insert(QStringLiteral("models"), modelsArray);
    if (!writer.putJson(RobotJun::sceneObjectsEntry(), sceneRoot))
    {
        errorMessage = writer.errorString();
        return false;
    }

    RobotWorldFloorGridParams floorParams;
    if (osgViewer_)
    {
        floorParams = osgViewer_->worldFloorGridParams();
    }
    if (!writer.putJson(
            RobotJun::sceneFloorEntry(),
            robotJunVariantMapToJson(floorParams.toMetadata())))
    {
        errorMessage = writer.errorString();
        return false;
    }

    writer.markSection(RobotJun::sceneSection());
    return true;
}

bool RobotModelViewerModule::loadFromProject(RobotJunProjectReader& reader, QString& errorMessage)
{
    errorMessage.clear();
    if (!reader.hasSection(RobotJun::sceneSection()))
    {
        return true;
    }
    if (!osgViewer_)
    {
        errorMessage = tr("三维视口未就绪");
        return false;
    }

    bool floorOk = false;
    const QJsonObject floorJson = reader.jsonObject(RobotJun::sceneFloorEntry(), &floorOk);
    if (floorOk)
    {
        const RobotWorldFloorGridParams floorParams =
            RobotWorldFloorGridParams::fromMetadata(robotJunVariantMapFromJson(floorJson));
        osgViewer_->setWorldFloorGridParams(floorParams);
        upsertDataObject(
            dataManager_,
            kRobotWorldFloorGridObjectId(),
            RobotDataSide::Backend,
            RobotDataKind::SceneObject,
            tr("世界地板网格"),
            QString::fromLatin1(kDataBackendSceneId),
            QString(),
            floorParams.toMetadata());
    }

    bool sceneOk = false;
    const QJsonObject sceneRoot = reader.jsonObject(RobotJun::sceneObjectsEntry(), &sceneOk);
    if (!sceneOk)
    {
        errorMessage = tr("工程包缺少场景数据：%1").arg(RobotJun::sceneObjectsEntry());
        return false;
    }

    int restored = 0;
    const QJsonArray modelsArray = sceneRoot.value(QStringLiteral("models")).toArray();
    for (const QJsonValue& value : modelsArray)
    {
        const QJsonObject entry = value.toObject();
        const QString kind = entry.value(QStringLiteral("kind")).toString();

        QString restoreError;
        bool ok = false;
        if (kind == QLatin1String(kProjectKindPointCloud))
        {
            ok = restoreProjectPointCloud(reader, entry, restoreError);
        }
        else if (kind == QLatin1String(kProjectKindCadMesh))
        {
            ok = restoreProjectCadModel(reader, entry, restoreError);
        }
        else
        {
            continue;
        }

        if (ok)
        {
            ++restored;
        }
        else
        {
            RV_LOG_WARN(tr("加载工程：%1").arg(restoreError));
        }
    }

    refreshSceneObjects();
    refreshTrajectoryPlanningCloudList();
    RV_LOG_INFO(tr("已从工程恢复 %1 个场景对象").arg(restored));
    return true;
}

void RobotModelViewerModule::resetProjectData()
{
    if (osgViewer_)
    {
        osgViewer_->clearSelection();
        osgViewer_->clearScene();
    }
    if (modelPropertiesPanel_)
    {
        modelPropertiesPanel_->clearSelection();
    }
    if (dataManager_)
    {
        dataManager_->clearSceneModels(QString::fromLatin1(kDataBackendSceneId));
    }
    occtWorkspace_.clear();
    refreshSceneObjects();
    refreshTrajectoryPlanningCloudList();
}

bool RobotModelViewerModule::restoreProjectPointCloud(
    RobotJunProjectReader& reader,
    const QJsonObject& entry,
    QString& errorMessage)
{
    const QString objectId = entry.value(QStringLiteral("id")).toString();
    const QString name = entry.value(QStringLiteral("name")).toString();
    const QString geometryEntry = entry.value(QStringLiteral("geometry")).toString();
    if (objectId.isEmpty() || geometryEntry.isEmpty())
    {
        errorMessage = tr("点云条目缺少 id 或几何路径");
        return false;
    }
    if (!dataManager_)
    {
        errorMessage = tr("数据管理器未就绪");
        return false;
    }

    bool blobOk = false;
    const QByteArray plyData = reader.blob(geometryEntry, &blobOk);
    if (!blobOk)
    {
        errorMessage = tr("读取点云数据失败：%1").arg(geometryEntry);
        return false;
    }

    RobotColoredPointCloud cloud;
    QString loadError;
    if (!RobotPlyPointCloudLoader::loadFromData(plyData, cloud, loadError))
    {
        errorMessage = tr("解析点云 %1 失败：%2").arg(name, loadError);
        return false;
    }

    const Pose6d pose = robotJunPoseFromJson(entry.value(QStringLiteral("pose")).toObject());
    const auto model = robotCreatePointCloudModel(
        objectId,
        name,
        entry.value(QStringLiteral("sourcePath")).toString(),
        cloud);
    if (!model)
    {
        errorMessage = tr("无法创建点云对象：%1").arg(name);
        return false;
    }
    model->setPose(pose);
    dataManager_->registerPointCloudModel(model, QString::fromLatin1(kDataBackendSceneId), false);

    RobotOsgModelLoadOptions options;
    options.modelId = objectId;
    options.displayName = name;
    options.sourcePath = model->sourcePath();
    options.kind = RobotOsgModelKind::PointCloud;
    options.vertexCount = model->cloud().pointCount();
    options.skipContentCentering = true;
    options.skipAutoFrame = true;
    applyPoseToLoadOptions(pose, options);

    if (!osgViewer_->displayColoredPointCloud(model->cloud(), options))
    {
        dataManager_->removeSceneModel(objectId);
        errorMessage = tr("点云 %1 显示失败").arg(name);
        return false;
    }
    return true;
}

bool RobotModelViewerModule::restoreProjectCadModel(
    RobotJunProjectReader& reader,
    const QJsonObject& entry,
    QString& errorMessage)
{
    const QString objectId = entry.value(QStringLiteral("id")).toString();
    const QString name = entry.value(QStringLiteral("name")).toString();
    const QString sourcePath = entry.value(QStringLiteral("sourcePath")).toString();
    const QString geometryEntry = entry.value(QStringLiteral("geometry")).toString();
    if (objectId.isEmpty() || geometryEntry.isEmpty())
    {
        errorMessage = tr("CAD 条目缺少 id 或几何路径");
        return false;
    }

    bool blobOk = false;
    const QByteArray shapeData = reader.blob(geometryEntry, &blobOk);
    if (!blobOk)
    {
        errorMessage = tr("读取 CAD 数据失败：%1").arg(geometryEntry);
        return false;
    }

    TopoDS_Shape shape;
    std::string occError;
    if (!RobotOcctShapeSerializer::readShape(
            std::string(shapeData.constData(), static_cast<size_t>(shapeData.size())),
            shape,
            occError))
    {
        errorMessage = tr("解析 CAD 模型 %1 失败：%2")
                           .arg(name, QString::fromUtf8(occError.c_str()));
        return false;
    }

    RobotOcctMeshData mesh;
    if (!RobotOcctShapeSerializer::meshFromShape(shape, mesh, occError))
    {
        errorMessage = tr("CAD 模型 %1 三角化失败：%2")
                           .arg(name, QString::fromUtf8(occError.c_str()));
        return false;
    }

    osg::ref_ptr<osg::Node> sceneNode = buildOsgNodeFromOcctMesh(mesh);
    if (!sceneNode)
    {
        errorMessage = tr("无法为 CAD 模型 %1 构建显示节点").arg(name);
        return false;
    }

    const Pose6d pose = robotJunPoseFromJson(entry.value(QStringLiteral("pose")).toObject());

    RobotOsgModelLoadOptions options;
    options.modelId = objectId;
    options.displayName = name;
    options.sourcePath = sourcePath;
    options.kind = RobotOsgModelKind::CadMesh;
    options.vertexCount = static_cast<int>(mesh.vertices.size() / 3);
    options.triangleCount = static_cast<int>(mesh.indices.size() / 3);
    options.hasEditableSolid = entry.value(QStringLiteral("hasEditableSolid")).toBool();
    options.skipAutoFrame = true;
    applyPoseToLoadOptions(pose, options);

    if (!osgViewer_->displayModel(sceneNode, options))
    {
        errorMessage = tr("CAD 模型 %1 显示失败").arg(name);
        return false;
    }

    occtWorkspace_.solidStore().registerSolid(
        objectId.toStdString(),
        shape,
        sourcePath.toStdString());
    return true;
}
