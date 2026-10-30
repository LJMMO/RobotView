#include "ui/RobotOsgViewerWidget.h"



#include "device/RobotArmDevice.h"

#include "simulation/RobotArmFrameKinematics.h"



#include "ui/RobotOsgModelRenderDialog.h"



#include "ui/RobotOsgGlCanvas.h"

#include "workspace/RobotOcctWorkspace.h"

#include "device/RobotDeviceRegistry.h"

#include "ui/RobotOsgViewToolbar.h"

#include "ui/RobotOsgProgramToolbar.h"

#include "ui/osg/RobotOsgModelInfo.h"

#include "ui/RobotAppTheme.h"



#include <QPalette>

#include <QResizeEvent>

#include <QShortcut>

#include <QShowEvent>



#include <algorithm>

#include <functional>

#include <osg/Node>



RobotOsgViewerWidget::RobotOsgViewerWidget(QWidget* parent)

    : QWidget(parent)

{

    setMinimumSize(400, 300);

    setAutoFillBackground(true);

    applyTheme();



    canvas_ = new RobotOsgGlCanvas(this);

    canvas_->setGeometry(0, 0, width(), height());



    setupToolbar();

    setupProgramToolbar();

    updateOverlayGeometry();



    connect(canvas_, &RobotOsgGlCanvas::modelSelected, this, [this](const RobotOsgModelInfo& info) {

        Q_EMIT modelSelected(info);

        if (info.kind == RobotOsgModelKind::PoseWaypoint)

        {

            Q_EMIT poseWaypointSelected(info.id);

        }

    });

    connect(canvas_, &RobotOsgGlCanvas::modelSelectionCleared, this, &RobotOsgViewerWidget::modelSelectionCleared);

    connect(canvas_, &RobotOsgGlCanvas::modelTransformChanged, this, &RobotOsgViewerWidget::modelTransformChanged);

    connect(canvas_, &RobotOsgGlCanvas::poseWaypointTransformed, this, &RobotOsgViewerWidget::poseWaypointTransformed);

    connect(

        canvas_,

        &RobotOsgGlCanvas::poseWaypointTransformGestureEnded,

        this,

        &RobotOsgViewerWidget::poseWaypointTransformGestureEnded);

    connect(canvas_, &RobotOsgGlCanvas::armJointsEdited, this, &RobotOsgViewerWidget::armJointsEdited);

    connect(canvas_, &RobotOsgGlCanvas::armJointsGestureEnded, this, &RobotOsgViewerWidget::armJointsGestureEnded);

    connect(canvas_, &RobotOsgGlCanvas::sceneModelsChanged, this, &RobotOsgViewerWidget::sceneModelsChanged);

    connect(canvas_, &RobotOsgGlCanvas::cadFeatureEdgePicked, this, &RobotOsgViewerWidget::cadFeatureEdgePicked);

    connect(canvas_, &RobotOsgGlCanvas::cadFeatureFacePicked, this, &RobotOsgViewerWidget::cadFeatureFacePicked);

    connect(canvas_, &RobotOsgGlCanvas::viewportGestureEnded, this, &RobotOsgViewerWidget::viewportGestureEnded);



    QShortcut* escShortcut = new QShortcut(QKeySequence(Qt::Key_Escape), this);

    escShortcut->setContext(Qt::WidgetWithChildrenShortcut);

    connect(escShortcut, &QShortcut::activated, this, [this]() {

        if (canvas_ && !canvas_->selectedModelId().isEmpty())

        {

            canvas_->clearSelection();

        }

        else

        {

            Q_EMIT modelSelectionCleared();

        }

    });

}



RobotOsgViewerWidget::~RobotOsgViewerWidget() = default;



void RobotOsgViewerWidget::performViewportEdit(const std::function<void()>& edit)

{

    if (!canvas_ || !edit)

    {

        return;

    }



    const RobotViewportState before = canvas_->captureViewportState();

    edit();

    const RobotViewportState after = canvas_->captureViewportState();

    if (!RobotOsgGlCanvas::viewportStatesEqual(before, after))

    {

        Q_EMIT viewportGestureEnded(before, after, RobotViewportUndoMerge::Discrete);

    }

}



void RobotOsgViewerWidget::applyViewportState(const RobotViewportState& state)

{

    if (canvas_)

    {

        canvas_->applyViewportState(state);

    }

}



void RobotOsgViewerWidget::setUndoRedoState(

    bool canUndo,

    bool canRedo,

    const QString& undoText,

    const QString& redoText)

{

    if (!toolbar_)

    {

        return;

    }



    toolbar_->setUndoEnabled(canUndo);

    toolbar_->setRedoEnabled(canRedo);

    toolbar_->setUndoToolTip(undoText.isEmpty() ? tr("撤销") : undoText);

    toolbar_->setRedoToolTip(redoText.isEmpty() ? tr("重做") : redoText);

}



void RobotOsgViewerWidget::setupToolbar()

{

    toolbar_ = new RobotOsgViewToolbar(this);

    toolbar_->raise();



    connect(toolbar_, &RobotOsgViewToolbar::undoRequested, this, &RobotOsgViewerWidget::undoRequested);

    connect(toolbar_, &RobotOsgViewToolbar::redoRequested, this, &RobotOsgViewerWidget::redoRequested);



    connect(toolbar_, &RobotOsgViewToolbar::viewFrontRequested, this, [this]() {

        performViewportEdit([this]() { canvas_->setStandardView(RobotOsgGlCanvas::StandardView::Front); });

    });

    connect(toolbar_, &RobotOsgViewToolbar::viewBackRequested, this, [this]() {

        performViewportEdit([this]() { canvas_->setStandardView(RobotOsgGlCanvas::StandardView::Back); });

    });

    connect(toolbar_, &RobotOsgViewToolbar::viewLeftRequested, this, [this]() {

        performViewportEdit([this]() { canvas_->setStandardView(RobotOsgGlCanvas::StandardView::Left); });

    });

    connect(toolbar_, &RobotOsgViewToolbar::viewRightRequested, this, [this]() {

        performViewportEdit([this]() { canvas_->setStandardView(RobotOsgGlCanvas::StandardView::Right); });

    });

    connect(toolbar_, &RobotOsgViewToolbar::viewTopRequested, this, [this]() {

        performViewportEdit([this]() { canvas_->setStandardView(RobotOsgGlCanvas::StandardView::Top); });

    });

    connect(toolbar_, &RobotOsgViewToolbar::viewBottomRequested, this, [this]() {

        performViewportEdit([this]() { canvas_->setStandardView(RobotOsgGlCanvas::StandardView::Bottom); });

    });

    connect(toolbar_, &RobotOsgViewToolbar::viewIsoFrontRightRequested, this, [this]() {

        performViewportEdit([this]() { canvas_->setStandardView(RobotOsgGlCanvas::StandardView::IsoFrontRight); });

    });

    connect(toolbar_, &RobotOsgViewToolbar::viewIsoBackLeftRequested, this, [this]() {

        performViewportEdit([this]() { canvas_->setStandardView(RobotOsgGlCanvas::StandardView::IsoBackLeft); });

    });

    connect(toolbar_, &RobotOsgViewToolbar::zoomInRequested, this, [this]() {

        performViewportEdit([this]() { canvas_->zoomView(1.25); });

    });

    connect(toolbar_, &RobotOsgViewToolbar::zoomOutRequested, this, [this]() {

        performViewportEdit([this]() { canvas_->zoomView(1.0 / 1.25); });

    });

    connect(toolbar_, &RobotOsgViewToolbar::frameContentRequested, this, [this]() {

        performViewportEdit([this]() { canvas_->frameContent(); });

    });

    connect(toolbar_, &RobotOsgViewToolbar::renderRequested, this, [this]() {

        openModelRenderDialog();

    });

}



void RobotOsgViewerWidget::setupProgramToolbar()

{

    programToolbar_ = new RobotOsgProgramToolbar(this);

    programToolbar_->raise();



    connect(programToolbar_, &RobotOsgProgramToolbar::playRequested, this, [this]() {

        if (programToolbar_)

        {

            Q_EMIT programPlaybackSpeedChanged(programToolbar_->playbackSpeed());

        }

        Q_EMIT programPlayRequested();

    });

    connect(programToolbar_, &RobotOsgProgramToolbar::pauseRequested, this, &RobotOsgViewerWidget::programPauseRequested);

    connect(programToolbar_, &RobotOsgProgramToolbar::stopRequested, this, &RobotOsgViewerWidget::programStopRequested);

    connect(

        programToolbar_,

        &RobotOsgProgramToolbar::playbackSpeedChanged,

        this,

        &RobotOsgViewerWidget::programPlaybackSpeedChanged);

}



void RobotOsgViewerWidget::openModelRenderDialog()

{

    if (!modelRenderDialog_)

    {

        modelRenderDialog_ = new RobotOsgModelRenderDialog(this);

        modelRenderDialog_->setAttribute(Qt::WA_DeleteOnClose, false);



        connect(modelRenderDialog_, &RobotOsgModelRenderDialog::applyColorRequested, this,

            [this](const QString& modelId, const QColor& color) {

                if (canvas_)

                {

                    canvas_->applyModelColor(modelId, color);

                }

            });

        connect(modelRenderDialog_, &RobotOsgModelRenderDialog::applyTextureRequested, this,

            [this](const QString& modelId, const QString& imagePath) {

                if (canvas_)

                {

                    canvas_->applyModelTexture(modelId, imagePath);

                }

            });

        connect(modelRenderDialog_, &RobotOsgModelRenderDialog::clearRenderRequested, this,

            [this](const QString& modelId) {

                if (canvas_)

                {

                    canvas_->clearModelRender(modelId);

                }

            });

    }



    if (canvas_)

    {

        modelRenderDialog_->setSceneModels(canvas_->sceneModels());

    }



    modelRenderDialog_->show();

    modelRenderDialog_->raise();

    modelRenderDialog_->activateWindow();

}



void RobotOsgViewerWidget::updateOverlayGeometry()

{

    if (canvas_)

    {

        canvas_->setGeometry(0, 0, width(), height());

    }



    if (toolbar_)

    {

        const int topMargin = 8;

        const int horizontalMargin = 10;



        toolbar_->adjustSize();

        const QSize toolbarSize = toolbar_->sizeHint();

        const int toolbarWidth = std::min(toolbarSize.width(), width() - horizontalMargin * 2);

        const int toolbarHeight = toolbarSize.height();

        const int x = std::max(horizontalMargin, (width() - toolbarWidth) / 2);



        toolbar_->setGeometry(x, topMargin, toolbarWidth, toolbarHeight);

        toolbar_->raise();

    }



    if (programToolbar_)

    {

        const int bottomMargin = 10;

        const int horizontalMargin = 10;



        programToolbar_->adjustSize();

        const QSize programToolbarSize = programToolbar_->sizeHint();

        const int programToolbarWidth =

            std::min(programToolbarSize.width(), width() - horizontalMargin * 2);

        const int programToolbarHeight = programToolbarSize.height();

        const int programX = std::max(horizontalMargin, (width() - programToolbarWidth) / 2);

        const int programY = std::max(bottomMargin, height() - bottomMargin - programToolbarHeight);



        programToolbar_->setGeometry(

            programX,

            programY,

            programToolbarWidth,

            programToolbarHeight);

        programToolbar_->raise();

    }

}



void RobotOsgViewerWidget::showEvent(QShowEvent* event)

{

    QWidget::showEvent(event);

    updateOverlayGeometry();

}



void RobotOsgViewerWidget::resizeEvent(QResizeEvent* event)

{

    QWidget::resizeEvent(event);

    updateOverlayGeometry();

}



bool RobotOsgViewerWidget::loadPointCloud(const QString& filePath)

{

    return canvas_ && canvas_->loadPointCloud(filePath);

}



bool RobotOsgViewerWidget::loadPointCloud(const RobotOsgModelLoadOptions& options, QString* errorMessage)

{

    return canvas_ && canvas_->loadPointCloud(options, errorMessage);

}



bool RobotOsgViewerWidget::displayNode(osg::Node* node, const QString& sourcePath)

{

    return canvas_ && canvas_->displayNode(node, sourcePath);

}



bool RobotOsgViewerWidget::displayModel(osg::Node* node, const RobotOsgModelLoadOptions& options)

{

    return canvas_ && canvas_->displayModel(node, options);

}



bool RobotOsgViewerWidget::displayColoredPointCloud(

    const RobotColoredPointCloud& cloud,

    const RobotOsgModelLoadOptions& options)

{

    return canvas_ && canvas_->displayColoredPointCloud(cloud, options);

}



bool RobotOsgViewerWidget::displayArticulatedArm(const std::shared_ptr<RobotArmDevice>& arm)

{

    return canvas_ && canvas_->displayArticulatedArm(arm);

}



void RobotOsgViewerWidget::updateArticulatedArm(const std::shared_ptr<RobotArmDevice>& arm)

{

    if (canvas_)

    {

        canvas_->updateArticulatedArm(arm);

    }

}



void RobotOsgViewerWidget::setEeTrajectoryRecording(bool enabled)

{

    if (canvas_)

    {

        canvas_->setEeTrajectoryRecording(enabled);

    }

}



void RobotOsgViewerWidget::clearEeTrajectory()

{

    if (canvas_)

    {

        canvas_->clearEeTrajectory();

    }

}



void RobotOsgViewerWidget::setPolishingPathPreview(

    const std::vector<Pose6d>& posesMm,

    bool showAxisX,

    bool showAxisY,

    bool showAxisZ,

    bool showPathLines)

{

    if (canvas_)

    {

        canvas_->setPolishingPathPreview(posesMm, showAxisX, showAxisY, showAxisZ, showPathLines);

    }

}



void RobotOsgViewerWidget::clearPolishingPathPreview()

{

    if (canvas_)

    {

        canvas_->clearPolishingPathPreview();

    }

}



void RobotOsgViewerWidget::setCadFeaturePickMode(int pickKind, const QString& modelId, bool continuous)

{

    if (canvas_)

    {

        canvas_->setCadFeaturePickMode(pickKind, modelId, continuous);

    }

}



bool RobotOsgViewerWidget::removeArticulatedArm(const QString& armId)

{

    return canvas_ && canvas_->removeArticulatedArm(armId);

}



bool RobotOsgViewerWidget::displayPoseWaypoint(

    const QString& id,

    const QString& name,

    const Pose6d& poseMm,

    const QString& armId)

{

    return canvas_ && canvas_->displayPoseWaypoint(id, name, poseMm, armId);

}



int RobotOsgViewerWidget::displayPoseWaypoints(

    const std::vector<QString>& ids,

    const std::vector<QString>& names,

    const std::vector<Pose6d>& posesMm,

    const QString& armId)

{

    return canvas_ ? canvas_->displayPoseWaypoints(ids, names, posesMm, armId) : 0;

}



int RobotOsgViewerWidget::removePoseWaypoints(const std::vector<QString>& ids)

{

    return canvas_ ? canvas_->removePoseWaypoints(ids) : 0;

}



bool RobotOsgViewerWidget::removePoseWaypoint(const QString& id)

{

    return canvas_ && canvas_->removeModelById(id);

}



void RobotOsgViewerWidget::setActive(bool active)

{

    if (toolbar_)

    {

        toolbar_->setVisible(active);

    }

    if (programToolbar_)

    {

        programToolbar_->setVisible(active);

    }

    if (canvas_)

    {

        canvas_->setActive(active);

    }

    if (active)

    {

        updateOverlayGeometry();

    }

}



bool RobotOsgViewerWidget::hasScene() const

{

    return canvas_ && canvas_->hasScene();

}



QString RobotOsgViewerWidget::scenePath() const

{

    return canvas_ ? canvas_->scenePath() : QString();

}



QList<RobotOsgModelInfo> RobotOsgViewerWidget::sceneModels() const

{

    return canvas_ ? canvas_->sceneModels() : QList<RobotOsgModelInfo>();

}



QHash<QString, RobotTransform3d> RobotOsgViewerWidget::modelShapeToWorldSceneMm() const

{

    return canvas_ ? canvas_->modelShapeToWorldSceneMm() : QHash<QString, RobotTransform3d>();

}



QString RobotOsgViewerWidget::selectedModelId() const

{

    return canvas_ ? canvas_->selectedModelId() : QString();

}



bool RobotOsgViewerWidget::selectModelById(const QString& modelId)

{

    return canvas_ && canvas_->selectModelById(modelId);

}



bool RobotOsgViewerWidget::removeModelById(const QString& modelId)

{

    return canvas_ && canvas_->removeModelById(modelId);

}



bool RobotOsgViewerWidget::setModelVisible(const QString& modelId, bool visible)

{

    return canvas_ && canvas_->setModelVisible(modelId, visible);

}



void RobotOsgViewerWidget::clearScene()

{

    if (canvas_)

    {

        canvas_->clearScene();

    }

}



void RobotOsgViewerWidget::clearSelection()

{

    if (canvas_)

    {

        canvas_->clearSelection();

    }

}



bool RobotOsgViewerWidget::replaceModelMesh(const QString& modelId, const RobotOcctMeshData& mesh)

{

    return canvas_ && canvas_->replaceModelMesh(modelId, mesh);

}



void RobotOsgViewerWidget::setModelPosition(double x, double y, double z)

{

    if (canvas_)

    {

        canvas_->setModelPosition(x, y, z);

    }

}



void RobotOsgViewerWidget::setModelRotation(double x, double y, double z)

{

    if (canvas_)

    {

        canvas_->setModelRotation(x, y, z);

    }

}



void RobotOsgViewerWidget::applyTheme()

{

    const RobotAppTheme::ThemeColors colors = RobotAppTheme::colorsFor(RobotAppTheme::currentTheme());



    QPalette palette = this->palette();

    palette.setColor(QPalette::Window, colors.viewerBackground);

    setPalette(palette);



    if (canvas_)

    {

        canvas_->setViewerBackgroundColor(colors.viewerBackground);

    }

    if (toolbar_)

    {

        toolbar_->applyTheme();

    }

    if (programToolbar_)

    {

        programToolbar_->applyTheme();

    }

}



void RobotOsgViewerWidget::setSceneLightingEnabled(bool enabled)

{

    if (canvas_)

    {

        canvas_->setSceneLightingEnabled(enabled);

    }

}



void RobotOsgViewerWidget::setWorldFloorGridParams(const RobotWorldFloorGridParams& params)

{

    if (canvas_)

    {

        canvas_->setWorldFloorGridParams(params);

    }

}



RobotWorldFloorGridParams RobotOsgViewerWidget::worldFloorGridParams() const

{

    return canvas_ ? canvas_->worldFloorGridParams() : RobotWorldFloorGridParams{};

}



void RobotOsgViewerWidget::setDataManager(RobotDataManager* manager)

{

    if (canvas_)

    {

        canvas_->setDataManager(manager);

    }

}



void RobotOsgViewerWidget::setOcctWorkspace(RobotOcctWorkspace* workspace)

{

    occtWorkspace_ = workspace;

    if (canvas_)

    {

        canvas_->setOcctWorkspace(workspace);

    }

}



void RobotOsgViewerWidget::setDeviceRegistry(RobotDeviceRegistry* registry)

{

    deviceRegistry_ = registry;

    if (canvas_)

    {

        canvas_->setDeviceRegistry(registry);

    }

}



void RobotOsgViewerWidget::setActiveFrameSetProvider(std::function<RobotArmFrameSet()> provider)

{

    if (!canvas_)

    {

        return;

    }

    canvas_->setActiveToolFrameLookup(

        [provider = std::move(provider)](const QString& armId) -> RobotArmFrameEntry {

            (void)armId;

            if (!provider)

            {

                return RobotArmFrameEntry{};

            }

            const RobotArmFrameSet frameSet = provider();

            const RobotArmFrameEntry* tool = RobotArmFrameKinematics::activeToolEntry(frameSet);

            return tool ? *tool : RobotArmFrameEntry{};

        });

}



bool RobotOsgViewerWidget::updatePoseWaypointPose(

    const QString& id,

    const Pose6d& poseMm,

    const QString& armId)

{

    return canvas_ && canvas_->updatePoseWaypointPose(id, poseMm, armId);

}

