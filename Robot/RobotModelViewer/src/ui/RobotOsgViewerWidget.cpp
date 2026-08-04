#include "ui/RobotOsgViewerWidget.h"

#include "device/RobotArmDevice.h"

#include "ui/RobotOsgModelRenderDialog.h"
#include "ui/RobotOsgModelOperationDialog.h"
#include "ui/RobotOsgSolidModelingDialog.h"
#include "ui/RobotOsgSolidModelingToolbar.h"
#include "ui/osg/RobotOsgModelEditController.h"

#include <QFileDialog>
#include <QMessageBox>

#include <QColor>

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
    setupSolidModelingToolbar();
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
    connect(canvas_, &RobotOsgGlCanvas::armJointsEdited, this, &RobotOsgViewerWidget::armJointsEdited);
    connect(canvas_, &RobotOsgGlCanvas::sceneModelsChanged, this, &RobotOsgViewerWidget::sceneModelsChanged);

    QShortcut* escShortcut = new QShortcut(QKeySequence(Qt::Key_Escape), this);
    escShortcut->setContext(Qt::WidgetWithChildrenShortcut);
    connect(escShortcut, &QShortcut::activated, this, [this]() {
        clearSelection();
    });
}

RobotOsgViewerWidget::~RobotOsgViewerWidget() = default;

void RobotOsgViewerWidget::setupToolbar()
{
    toolbar_ = new RobotOsgViewToolbar(this);
    toolbar_->raise();

    connect(toolbar_, &RobotOsgViewToolbar::viewFrontRequested, this, [this]() {
        canvas_->setStandardView(RobotOsgGlCanvas::StandardView::Front);
    });
    connect(toolbar_, &RobotOsgViewToolbar::viewBackRequested, this, [this]() {
        canvas_->setStandardView(RobotOsgGlCanvas::StandardView::Back);
    });
    connect(toolbar_, &RobotOsgViewToolbar::viewLeftRequested, this, [this]() {
        canvas_->setStandardView(RobotOsgGlCanvas::StandardView::Left);
    });
    connect(toolbar_, &RobotOsgViewToolbar::viewRightRequested, this, [this]() {
        canvas_->setStandardView(RobotOsgGlCanvas::StandardView::Right);
    });
    connect(toolbar_, &RobotOsgViewToolbar::viewTopRequested, this, [this]() {
        canvas_->setStandardView(RobotOsgGlCanvas::StandardView::Top);
    });
    connect(toolbar_, &RobotOsgViewToolbar::viewBottomRequested, this, [this]() {
        canvas_->setStandardView(RobotOsgGlCanvas::StandardView::Bottom);
    });
    connect(toolbar_, &RobotOsgViewToolbar::viewIsoFrontRightRequested, this, [this]() {
        canvas_->setStandardView(RobotOsgGlCanvas::StandardView::IsoFrontRight);
    });
    connect(toolbar_, &RobotOsgViewToolbar::viewIsoBackLeftRequested, this, [this]() {
        canvas_->setStandardView(RobotOsgGlCanvas::StandardView::IsoBackLeft);
    });
    connect(toolbar_, &RobotOsgViewToolbar::zoomInRequested, this, [this]() {
        canvas_->zoomView(1.25);
    });
    connect(toolbar_, &RobotOsgViewToolbar::zoomOutRequested, this, [this]() {
        canvas_->zoomView(1.0 / 1.25);
    });
    connect(toolbar_, &RobotOsgViewToolbar::frameContentRequested, this, [this]() {
        canvas_->frameContent();
    });
    connect(toolbar_, &RobotOsgViewToolbar::renderRequested, this, [this]() {
        openModelRenderDialog();
    });
    connect(toolbar_, &RobotOsgViewToolbar::modelOperationRequested, this, [this]() {
        openModelOperationDialog();
    });
    connect(toolbar_, &RobotOsgViewToolbar::solidModelingRequested, this, [this]() {
        openSolidModelingDialog();
    });
}

void RobotOsgViewerWidget::setupProgramToolbar()
{
    programToolbar_ = new RobotOsgProgramToolbar(this);
    programToolbar_->raise();

    connect(programToolbar_, &RobotOsgProgramToolbar::playRequested, this, &RobotOsgViewerWidget::programPlayRequested);
    connect(programToolbar_, &RobotOsgProgramToolbar::pauseRequested, this, &RobotOsgViewerWidget::programPauseRequested);
    connect(programToolbar_, &RobotOsgProgramToolbar::stopRequested, this, &RobotOsgViewerWidget::programStopRequested);
}

void RobotOsgViewerWidget::setupSolidModelingToolbar()
{
    solidModelingToolbar_ = new RobotOsgSolidModelingToolbar(this);
    solidModelingToolbar_->hide();
    solidModelingToolbar_->raise();

    connect(solidModelingToolbar_, &RobotOsgSolidModelingToolbar::vertexSketchRequested, this, [this]() {
        if (!solidModelingDialog_ || !canvas_)
        {
            return;
        }
        canvas_->setSolidModelingTargetModelId(solidModelingDialog_->selectedModelId());
        solidModelingDialog_->requestVertexSketchPlane();
        canvas_->setSolidModelingInteractionMode(5);
    });
    connect(solidModelingToolbar_, &RobotOsgSolidModelingToolbar::lineToolRequested, this, [this]() {
        activateSolidModelingDrawTool(0);
    });
    connect(solidModelingToolbar_, &RobotOsgSolidModelingToolbar::arcToolRequested, this, [this]() {
        activateSolidModelingDrawTool(1);
    });
    connect(solidModelingToolbar_, &RobotOsgSolidModelingToolbar::rectangleToolRequested, this, [this]() {
        activateSolidModelingDrawTool(2);
    });
    connect(solidModelingToolbar_, &RobotOsgSolidModelingToolbar::circleToolRequested, this, [this]() {
        activateSolidModelingDrawTool(3);
    });
    connect(solidModelingToolbar_, &RobotOsgSolidModelingToolbar::extrudeBossRequested, this, [this]() {
        if (solidModelingDialog_)
        {
            if (solidModelingToolbar_)
            {
                solidModelingDialog_->setExtrudeDirectionIndex(solidModelingToolbar_->extrudeDirectionIndex());
            }
            solidModelingDialog_->requestExtrudeBoss();
        }
    });
    connect(solidModelingToolbar_, &RobotOsgSolidModelingToolbar::extrudeCutRequested, this, [this]() {
        if (solidModelingDialog_)
        {
            if (solidModelingToolbar_)
            {
                solidModelingDialog_->setExtrudeDirectionIndex(solidModelingToolbar_->extrudeDirectionIndex());
            }
            solidModelingDialog_->requestExtrudeCut();
        }
    });
    connect(solidModelingToolbar_, &RobotOsgSolidModelingToolbar::applySketchRequested, this, [this]() {
        if (solidModelingDialog_)
        {
            solidModelingDialog_->requestApplySketch();
        }
    });
    connect(solidModelingToolbar_, &RobotOsgSolidModelingToolbar::exitModelingRequested, this, [this]() {
        if (solidModelingDialog_)
        {
            solidModelingDialog_->hide();
        }
    });
}

void RobotOsgViewerWidget::activateSolidModelingDrawTool(int toolIndex)
{
    if (!solidModelingDialog_ || !canvas_)
    {
        return;
    }
    canvas_->setSolidModelingTargetModelId(solidModelingDialog_->selectedModelId());
    solidModelingDialog_->activateViewportSketchTool(toolIndex);
    canvas_->setSolidModelingInteractionMode(1);
    canvas_->setSolidModelingSketchTool(toolIndex);
    if (solidModelingToolbar_)
    {
        solidModelingToolbar_->setActiveTool(toolIndex);
    }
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

void RobotOsgViewerWidget::openModelOperationDialog()
{
    if (!modelOperationDialog_)
    {
        modelOperationDialog_ = new RobotOsgModelOperationDialog(this);
        modelOperationDialog_->setAttribute(Qt::WA_DeleteOnClose, false);

        connect(modelOperationDialog_, &RobotOsgModelOperationDialog::operationModeActiveChanged, this,
            [this](bool active) {
                if (canvas_)
                {
                    canvas_->setModelOperationModeActive(active);
                }
            });

        connect(modelOperationDialog_, &RobotOsgModelOperationDialog::operationConfigChanged, this,
            [this]() {
                if (!canvas_ || !modelOperationDialog_)
                {
                    return;
                }

                canvas_->setModelOperationConfig(
                    modelOperationDialog_->selectedModelId(),
                    modelOperationDialog_->radius(),
                    modelOperationDialog_->depth(),
                    modelOperationDialog_->selectedToolType(),
                    modelOperationDialog_->selectedFillDirectionMode(),
                    modelOperationDialog_->isLongPressMode()
                        ? RobotOsgCutInteractionMode::LongPress
                        : RobotOsgCutInteractionMode::Click);
            });

        connect(modelOperationDialog_, &RobotOsgModelOperationDialog::clearVisualHolesRequested, this,
            [this](const QString& modelId) {
                if (!canvas_ || !modelOperationDialog_)
                {
                    return;
                }

                canvas_->clearVisualHoles(modelId);
                modelOperationDialog_->setStatusText(tr("已清除视觉挖洞"));
            });

        connect(modelOperationDialog_, &RobotOsgModelOperationDialog::exportStepRequested, this,
            [this](const QString& modelId) {
                if (!canvas_)
                {
                    return;
                }

                const QString filePath = QFileDialog::getSaveFileName(
                    this,
                    tr("导出 STEP"),
                    QString(),
                    tr("STEP 文件 (*.step *.stp);;所有文件 (*.*)"));
                if (filePath.isEmpty())
                {
                    return;
                }

                QString errorMessage;
                if (!canvas_->exportModelStep(modelId, filePath, errorMessage))
                {
                    QMessageBox::warning(this, tr("导出失败"), errorMessage);
                    return;
                }

                modelOperationDialog_->setStatusText(tr("已导出 STEP: %1").arg(filePath));
            });

        connect(modelOperationDialog_, &RobotOsgModelOperationDialog::exportStlRequested, this,
            [this](const QString& modelId) {
                if (!canvas_)
                {
                    return;
                }

                const QString filePath = QFileDialog::getSaveFileName(
                    this,
                    tr("导出 STL"),
                    QString(),
                    tr("STL 文件 (*.stl);;所有文件 (*.*)"));
                if (filePath.isEmpty())
                {
                    return;
                }

                QString errorMessage;
                if (!canvas_->exportModelStl(modelId, filePath, errorMessage))
                {
                    QMessageBox::warning(this, tr("导出失败"), errorMessage);
                    return;
                }

                modelOperationDialog_->setStatusText(tr("已导出 STL: %1").arg(filePath));
            });

        connect(modelOperationDialog_, &RobotOsgModelOperationDialog::restoreImportRequested, this,
            [this](const QString& modelId) {
                if (canvas_)
                {
                    canvas_->restoreModelImportState(modelId);
                }
            });

        connect(canvas_, &RobotOsgGlCanvas::modelOperationStatus, modelOperationDialog_, &RobotOsgModelOperationDialog::setStatusText);
        connect(canvas_, &RobotOsgGlCanvas::modelOperationBusyChanged, modelOperationDialog_, &RobotOsgModelOperationDialog::setCutBusy);
        connect(canvas_, &RobotOsgGlCanvas::sceneModelsChanged, this, [this]() {
            if (modelOperationDialog_ && modelOperationDialog_->isVisible() && canvas_)
            {
                modelOperationDialog_->setSceneModels(canvas_->sceneModels());
            }
        });
    }

    if (canvas_)
    {
        modelOperationDialog_->setSceneModels(canvas_->sceneModels());
    }

    modelOperationDialog_->show();
    modelOperationDialog_->raise();
    modelOperationDialog_->activateWindow();
}

void RobotOsgViewerWidget::openSolidModelingDialog()
{
    if (!solidModelingDialog_)
    {
        solidModelingDialog_ = new RobotOsgSolidModelingDialog(this);
        solidModelingDialog_->setAttribute(Qt::WA_DeleteOnClose, false);
        if (occtWorkspace_)
        {
            solidModelingDialog_->setOcctWorkspace(occtWorkspace_);
        }

        connect(solidModelingDialog_, &RobotOsgSolidModelingDialog::modelingModeActiveChanged, this,
            [this](bool active) {
                if (canvas_)
                {
                    canvas_->setSolidModelingModeActive(active);
                }
                if (solidModelingToolbar_)
                {
                    solidModelingToolbar_->setVisible(active);
                    if (active)
                    {
                        updateOverlayGeometry();
                    }
                }
            });

        connect(solidModelingDialog_, &RobotOsgSolidModelingDialog::rebuildRequested, this,
            [this](const QString& modelId) {
                if (!canvas_ || !solidModelingDialog_)
                {
                    return;
                }

                QString errorMessage;
                if (!canvas_->rebuildSolidModelingPart(
                        modelId,
                        solidModelingDialog_->activePartId(),
                        errorMessage))
                {
                    solidModelingDialog_->setStatusText(errorMessage);
                    return;
                }

                solidModelingDialog_->setStatusText(tr("零件重建完成"));
                Q_EMIT solidModelingEdited();
            });

        connect(solidModelingDialog_, &RobotOsgSolidModelingDialog::frameSketchPlaneRequested, this,
            [this](int planeKindIndex) {
                if (canvas_)
                {
                    canvas_->frameStandardSketchPlane(planeKindIndex);
                }
            });

        connect(solidModelingDialog_, &RobotOsgSolidModelingDialog::frameCustomSketchPlaneRequested, this,
            [this](double ox, double oy, double oz, double nx, double ny, double nz, double xx, double xy, double xz) {
                if (canvas_)
                {
                    canvas_->frameCustomSketchPlane(ox, oy, oz, nx, ny, nz, xx, xy, xz);
                }
            });

        connect(solidModelingDialog_, &RobotOsgSolidModelingDialog::blankPartRequested, this,
            [this](const QString& partId) {
                if (!canvas_ || !solidModelingDialog_)
                {
                    return;
                }
                QString modelId;
                QString errorMessage;
                if (!canvas_->createBlankPartModel(partId, modelId, errorMessage))
                {
                    solidModelingDialog_->setStatusText(errorMessage);
                    return;
                }
                solidModelingDialog_->onBlankPartModelCreated(partId, modelId);
                solidModelingDialog_->setSceneModels(canvas_->sceneModels());
                Q_EMIT solidModelingEdited();
            });

        connect(solidModelingDialog_, &RobotOsgSolidModelingDialog::exportPartRequested, this,
            [this](const QString& modelId) {
                if (!canvas_ || !solidModelingDialog_)
                {
                    return;
                }
                const QString filePath = QFileDialog::getSaveFileName(
                    this,
                    tr("导出 STEP"),
                    modelId + QStringLiteral(".step"),
                    tr("STEP 文件 (*.step *.stp)"));
                if (filePath.isEmpty())
                {
                    return;
                }
                QString errorMessage;
                if (!canvas_->exportModelStep(modelId, filePath, errorMessage))
                {
                    solidModelingDialog_->setStatusText(errorMessage);
                    return;
                }
                solidModelingDialog_->setStatusText(tr("已导出 STEP: %1").arg(filePath));
            });

        connect(solidModelingDialog_, &RobotOsgSolidModelingDialog::enterViewportSketchRequested, this,
            [this](bool active) {
                if (!canvas_)
                {
                    return;
                }
                if (active && solidModelingDialog_)
                {
                    canvas_->setSolidModelingTargetModelId(solidModelingDialog_->selectedModelId());
                    QList<QPair<QPointF, QPointF>> lines;
                    QList<QPair<QPointF, QPointF>> rectangles;
                    QList<QPair<QPointF, double>> circles;
                    solidModelingDialog_->exportSketchOverlayData(lines, rectangles, circles);
                    canvas_->syncSolidModelingSketchOverlay(lines, rectangles, circles);
                    canvas_->updateSolidModelingSketchPlaneFromSelection(
                        solidModelingDialog_->activePartId(),
                        solidModelingDialog_->selectedFeatureId());
                    canvas_->setSolidModelingSketchTool(solidModelingDialog_->pendingViewportSketchTool());
                    if (solidModelingToolbar_)
                    {
                        solidModelingToolbar_->setActiveTool(solidModelingDialog_->pendingViewportSketchTool());
                    }
                }
                canvas_->setSolidModelingInteractionMode(active ? 1 : 0);
            });

        connect(solidModelingDialog_, &RobotOsgSolidModelingDialog::enterFacePickRequested, this,
            [this](bool active) {
                if (canvas_)
                {
                    if (active && solidModelingDialog_)
                    {
                        canvas_->setSolidModelingTargetModelId(solidModelingDialog_->selectedModelId());
                    }
                    canvas_->setSolidModelingInteractionMode(active ? 2 : 0);
                }
            });

        connect(solidModelingDialog_, &RobotOsgSolidModelingDialog::enterThreePointPlaneRequested, this,
            [this](bool active) {
                if (canvas_)
                {
                    if (active && solidModelingDialog_)
                    {
                        canvas_->setSolidModelingTargetModelId(solidModelingDialog_->selectedModelId());
                    }
                    canvas_->setSolidModelingInteractionMode(active ? 3 : 0);
                }
            });

        connect(solidModelingDialog_, &RobotOsgSolidModelingDialog::enterEdgePickRequested, this,
            [this](bool active) {
                if (canvas_)
                {
                    if (active && solidModelingDialog_)
                    {
                        canvas_->setSolidModelingTargetModelId(solidModelingDialog_->selectedModelId());
                    }
                    canvas_->setSolidModelingInteractionMode(active ? 4 : 0);
                }
            });

        connect(solidModelingDialog_, &RobotOsgSolidModelingDialog::enterVertexPickRequested, this,
            [this](bool active) {
                if (canvas_)
                {
                    if (active && solidModelingDialog_)
                    {
                        canvas_->setSolidModelingTargetModelId(solidModelingDialog_->selectedModelId());
                    }
                    canvas_->setSolidModelingInteractionMode(active ? 5 : 0);
                }
            });

        connect(solidModelingDialog_, &RobotOsgSolidModelingDialog::syncViewportSketchOverlayRequested, this,
            [this]() {
                if (!canvas_ || !solidModelingDialog_)
                {
                    return;
                }
                QList<QPair<QPointF, QPointF>> lines;
                QList<QPair<QPointF, QPointF>> rectangles;
                QList<QPair<QPointF, double>> circles;
                solidModelingDialog_->exportSketchOverlayData(lines, rectangles, circles);
                canvas_->syncSolidModelingSketchOverlay(lines, rectangles, circles);
            });

        connect(canvas_, &RobotOsgGlCanvas::solidModelingFacePlanePicked, solidModelingDialog_,
            &RobotOsgSolidModelingDialog::onFacePlanePicked);
        connect(canvas_, &RobotOsgGlCanvas::solidModelingThreePointPlanePicked, solidModelingDialog_,
            &RobotOsgSolidModelingDialog::onThreePointPlanePicked);
        connect(canvas_, &RobotOsgGlCanvas::solidModelingThreePointPlanePicked, this,
            [this]() {
                if (canvas_)
                {
                    canvas_->setSolidModelingInteractionMode(0);
                }
            });
        connect(canvas_, &RobotOsgGlCanvas::solidModelingEdgeIndexPicked, solidModelingDialog_,
            &RobotOsgSolidModelingDialog::onEdgeIndexPicked);
        connect(canvas_, &RobotOsgGlCanvas::solidModelingViewportSketchChanged, this,
            [this]() {
                if (!canvas_ || !solidModelingDialog_)
                {
                    return;
                }
                QList<QPair<QPointF, QPointF>> lines;
                QList<QPair<QPointF, QPointF>> rectangles;
                QList<QPair<QPointF, double>> circles;
                canvas_->getSolidModelingViewportSketch(lines, rectangles, circles);
                solidModelingDialog_->applyViewportSketchData(lines, rectangles, circles);
            });
        connect(canvas_, &RobotOsgGlCanvas::solidModelingStatus, solidModelingDialog_,
            &RobotOsgSolidModelingDialog::setStatusText);

        connect(canvas_, &RobotOsgGlCanvas::sceneModelsChanged, this, [this]() {
            if (solidModelingDialog_ && solidModelingDialog_->isVisible() && canvas_)
            {
                solidModelingDialog_->setSceneModels(canvas_->sceneModels());
            }
        });
    }

    if (canvas_)
    {
        solidModelingDialog_->setSceneModels(canvas_->sceneModels());
        canvas_->setSolidModelingTargetModelId(solidModelingDialog_->selectedModelId());
    }

    solidModelingDialog_->show();
    solidModelingDialog_->raise();
    solidModelingDialog_->activateWindow();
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

    if (solidModelingToolbar_ && solidModelingToolbar_->isVisible())
    {
        const int topMargin = 8;
        const int horizontalMargin = 10;
        const int toolbarGap = 6;

        solidModelingToolbar_->adjustSize();
        const QSize modelingToolbarSize = solidModelingToolbar_->sizeHint();
        const int modelingToolbarWidth =
            std::min(modelingToolbarSize.width(), width() - horizontalMargin * 2);
        const int modelingToolbarHeight = modelingToolbarSize.height();
        const int modelingX = std::max(horizontalMargin, (width() - modelingToolbarWidth) / 2);
        int modelingY = topMargin;
        if (toolbar_ && toolbar_->isVisible())
        {
            modelingY = toolbar_->geometry().bottom() + toolbarGap;
        }

        solidModelingToolbar_->setGeometry(
            modelingX,
            modelingY,
            modelingToolbarWidth,
            modelingToolbarHeight);
        solidModelingToolbar_->raise();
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

void RobotOsgViewerWidget::setPolishingPathPreview(const std::vector<Pose6d>& posesMeters)
{
    if (canvas_)
    {
        canvas_->setPolishingPathPreview(posesMeters);
    }
}

void RobotOsgViewerWidget::clearPolishingPathPreview()
{
    if (canvas_)
    {
        canvas_->clearPolishingPathPreview();
    }
}

bool RobotOsgViewerWidget::removeArticulatedArm(const QString& armId)
{
    return canvas_ && canvas_->removeArticulatedArm(armId);
}

bool RobotOsgViewerWidget::displayPoseWaypoint(
    const QString& id,
    const QString& name,
    const Pose6d& poseMeters,
    const QString& armId)
{
    return canvas_ && canvas_->displayPoseWaypoint(id, name, poseMeters, armId);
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

void RobotOsgViewerWidget::setModelOperationModeActive(bool active)
{
    if (canvas_)
    {
        canvas_->setModelOperationModeActive(active);
    }
}

void RobotOsgViewerWidget::setModelOperationConfig(
    const QString& modelId,
    double primarySize,
    double depth,
    RobotOsgModelEditTool toolType,
    RobotOsgFillDirectionMode fillDirectionMode,
    RobotOsgCutInteractionMode interactionMode)
{
    if (canvas_)
    {
        canvas_->setModelOperationConfig(
            modelId, primarySize, depth, toolType, fillDirectionMode, interactionMode);
    }
}

void RobotOsgViewerWidget::clearVisualHoles(const QString& modelId)
{
    if (canvas_)
    {
        canvas_->clearVisualHoles(modelId);
    }
}

bool RobotOsgViewerWidget::isModelOperationModeActive() const
{
    return canvas_ && canvas_->isModelOperationModeActive();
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
    if (solidModelingToolbar_)
    {
        solidModelingToolbar_->applyTheme();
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
    if (solidModelingDialog_)
    {
        solidModelingDialog_->setOcctWorkspace(workspace);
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
