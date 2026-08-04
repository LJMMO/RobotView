#include "ui/RobotOsgSolidModelingDialog.h"

#include "ui/RobotOsgSketchEditorWidget.h"

#include "workspace/RobotOcctWorkspace.h"

#include "part/RobotOcctFeatures.h"
#include "part/RobotOcctModelingTypes.h"
#include "part/RobotOcctPartDocument.h"
#include "part/RobotOcctPartDocumentStore.h"
#include "sketch/RobotOcctSketchPlane.h"
#include "solid/RobotOcctSolidStore.h"

#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QInputDialog>
#include <QLabel>
#include <QListWidget>
#include <QLineEdit>
#include <QMenu>
#include <QMessageBox>
#include <QPushButton>
#include <QSplitter>
#include <QStackedWidget>
#include <QVBoxLayout>

#include <QUuid>

#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

namespace
{
    RobotOcctSketchPlaneKind planeKindFromComboIndex(int index)
    {
        switch (index)
        {
        case 1:
            return RobotOcctSketchPlaneKind::StandardTop;
        case 2:
            return RobotOcctSketchPlaneKind::StandardRight;
        case 3:
            return RobotOcctSketchPlaneKind::FaceReference;
        case 4:
            return RobotOcctSketchPlaneKind::ThreePoint;
        default:
            return RobotOcctSketchPlaneKind::StandardFront;
        }
    }
}

RobotOsgSolidModelingDialog::RobotOsgSolidModelingDialog(QWidget* parent)
    : QDialog(parent)
{
    setWindowTitle(tr("Solid 建模"));
    setModal(false);
    resize(980, 680);
    setupUi();
}

void RobotOsgSolidModelingDialog::setupUi()
{
    auto* rootLayout = new QVBoxLayout(this);

    auto* hint = new QLabel(tr("SolidWorks 式参数化建模：特征树驱动重建。支持新建空白零件、导入体编辑、视口草图、面/三点定面、边选倒角。"));
    hint->setWordWrap(true);
    rootLayout->addWidget(hint);

    auto* modelRow = new QHBoxLayout;
    modelRow->addWidget(new QLabel(tr("目标模型:")));
    modelCombo_ = new QComboBox;
    modelCombo_->setMinimumWidth(240);
    modelRow->addWidget(modelCombo_, 1);
    rootLayout->addLayout(modelRow);

    auto* toolRow = new QHBoxLayout;
    auto addTool = [this, toolRow](const QString& text, auto slot) {
        auto* button = new QPushButton(text);
        connect(button, &QPushButton::clicked, this, slot);
        toolRow->addWidget(button);
    };
    addTool(tr("新建零件"), &RobotOsgSolidModelingDialog::onNewPart);
    addTool(tr("关联导入体"), &RobotOsgSolidModelingDialog::onAttachImport);
    addTool(tr("草图"), &RobotOsgSolidModelingDialog::onAddSketch);
    addTool(tr("面草图"), &RobotOsgSolidModelingDialog::onAddSketchOnFace);
    addTool(tr("三点面"), &RobotOsgSolidModelingDialog::onAddSketchThreePoint);
    addTool(tr("拉伸凸台"), &RobotOsgSolidModelingDialog::onAddExtrudeBoss);
    addTool(tr("拉伸切除"), &RobotOsgSolidModelingDialog::onAddExtrudeCut);
    addTool(tr("旋转凸台"), &RobotOsgSolidModelingDialog::onAddRevolveBoss);
    addTool(tr("旋转切除"), &RobotOsgSolidModelingDialog::onAddRevolveCut);
    addTool(tr("倒圆角"), &RobotOsgSolidModelingDialog::onAddFillet);
    addTool(tr("倒角"), &RobotOsgSolidModelingDialog::onAddChamfer);
    addTool(tr("重建"), &RobotOsgSolidModelingDialog::onRebuild);
    addTool(tr("导出 STEP"), &RobotOsgSolidModelingDialog::onExportPart);
    rootLayout->addLayout(toolRow);

    auto* treeToolRow = new QHBoxLayout;
    auto addTreeTool = [this, treeToolRow](const QString& text, auto slot) {
        auto* button = new QPushButton(text);
        connect(button, &QPushButton::clicked, this, slot);
        treeToolRow->addWidget(button);
    };
    addTreeTool(tr("删除特征"), &RobotOsgSolidModelingDialog::onDeleteFeature);
    addTreeTool(tr("上移"), &RobotOsgSolidModelingDialog::onMoveFeatureUp);
    addTreeTool(tr("下移"), &RobotOsgSolidModelingDialog::onMoveFeatureDown);
    addTreeTool(tr("重命名"), &RobotOsgSolidModelingDialog::onRenameFeature);
    addTreeTool(tr("选边"), &RobotOsgSolidModelingDialog::onPickEdges);
    addTreeTool(tr("清除选边"), &RobotOsgSolidModelingDialog::onClearPickedEdges);
    rootLayout->addLayout(treeToolRow);

    auto* splitter = new QSplitter(Qt::Horizontal);
    featureTree_ = new QListWidget;
    featureTree_->setMinimumWidth(220);
    featureTree_->setContextMenuPolicy(Qt::CustomContextMenu);
    connect(featureTree_, &QListWidget::itemDoubleClicked, this, &RobotOsgSolidModelingDialog::onFeatureItemDoubleClicked);
    splitter->addWidget(featureTree_);

    auto* rightPanel = new QWidget;
    auto* rightLayout = new QVBoxLayout(rightPanel);

    propertyStack_ = new QStackedWidget;
    auto* emptyPage = new QLabel(tr("选择特征以编辑参数"));
    emptyPage->setAlignment(Qt::AlignCenter);
    propertyStack_->addWidget(emptyPage);

    auto* extrudePage = new QWidget;
    auto* extrudeForm = new QFormLayout(extrudePage);
    depthSpin_ = new QDoubleSpinBox;
    depthSpin_->setRange(0.0001, 1.0e6);
    depthSpin_->setValue(10.0);
    extrudeForm->addRow(tr("拉伸深度:"), depthSpin_);
    extrudeDirectionCombo_ = new QComboBox;
    extrudeDirectionCombo_->addItem(tr("单向"));
    extrudeDirectionCombo_->addItem(tr("反向"));
    extrudeDirectionCombo_->addItem(tr("中平面"));
    extrudeForm->addRow(tr("拉伸方向:"), extrudeDirectionCombo_);
    propertyStack_->addWidget(extrudePage);

    auto* filletPage = new QWidget;
    auto* filletForm = new QFormLayout(filletPage);
    filletSpin_ = new QDoubleSpinBox;
    filletSpin_->setRange(0.0001, 1.0e6);
    filletSpin_->setValue(1.0);
    filletForm->addRow(tr("圆角半径:"), filletSpin_);
    propertyStack_->addWidget(filletPage);

    auto* chamferPage = new QWidget;
    auto* chamferForm = new QFormLayout(chamferPage);
    chamferSpin_ = new QDoubleSpinBox;
    chamferSpin_->setRange(0.0001, 1.0e6);
    chamferSpin_->setValue(1.0);
    chamferForm->addRow(tr("倒角距离:"), chamferSpin_);
    propertyStack_->addWidget(chamferPage);

    auto* revolvePage = new QWidget;
    auto* revolveForm = new QFormLayout(revolvePage);
    revolveAngleSpin_ = new QDoubleSpinBox;
    revolveAngleSpin_->setRange(0.1, 360.0);
    revolveAngleSpin_->setValue(360.0);
    revolveForm->addRow(tr("旋转角度:"), revolveAngleSpin_);
    propertyStack_->addWidget(revolvePage);

    rightLayout->addWidget(propertyStack_);

    sketchEditGroup_ = new QGroupBox(tr("草图编辑（Shift 约束水平/竖直）"));
    auto* sketchLayout = new QVBoxLayout(sketchEditGroup_);
    auto* sketchToolRow = new QHBoxLayout;
    auto* lineToolButton = new QPushButton(tr("直线"));
    auto* rectToolButton = new QPushButton(tr("矩形"));
    auto* circleToolButton = new QPushButton(tr("圆"));
    viewportSketchButton_ = new QPushButton(tr("视口草图"));
    auto* enterSketchButton = new QPushButton(tr("进入草图视图"));
    auto* applySketchButton = new QPushButton(tr("应用草图"));
    sketchToolRow->addWidget(lineToolButton);
    sketchToolRow->addWidget(rectToolButton);
    sketchToolRow->addWidget(circleToolButton);
    sketchToolRow->addWidget(viewportSketchButton_);
    sketchToolRow->addWidget(enterSketchButton);
    sketchToolRow->addWidget(applySketchButton);
    sketchLayout->addLayout(sketchToolRow);

    auto* planeRow = new QHBoxLayout;
    planeRow->addWidget(new QLabel(tr("草图平面:")));
    sketchPlaneCombo_ = new QComboBox;
    sketchPlaneCombo_->addItem(tr("前视 (Front)"));
    sketchPlaneCombo_->addItem(tr("上视 (Top)"));
    sketchPlaneCombo_->addItem(tr("右视 (Right)"));
    sketchPlaneCombo_->addItem(tr("面参考"));
    sketchPlaneCombo_->addItem(tr("三点定义"));
    planeRow->addWidget(sketchPlaneCombo_, 1);
    sketchLayout->addLayout(planeRow);

    sketchEditor_ = new RobotOsgSketchEditorWidget;
    sketchEditor_->setMinimumHeight(260);
    sketchLayout->addWidget(sketchEditor_);
    rightLayout->addWidget(sketchEditGroup_, 1);

    edgePickLabel_ = new QLabel(tr("已选边: 无"));
    rightLayout->addWidget(edgePickLabel_);

    suppressButton_ = new QPushButton(tr("抑制/解除抑制"));
    rightLayout->addWidget(suppressButton_);

    splitter->addWidget(rightPanel);
    splitter->setStretchFactor(1, 1);
    rootLayout->addWidget(splitter, 1);

    statusLabel_ = new QLabel(tr("就绪"));
    statusLabel_->setWordWrap(true);
    rootLayout->addWidget(statusLabel_);

    auto* closeRow = new QHBoxLayout;
    closeRow->addStretch();
    auto* closeButton = new QPushButton(tr("关闭"));
    closeRow->addWidget(closeButton);
    rootLayout->addLayout(closeRow);

    connect(modelCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &RobotOsgSolidModelingDialog::onModelChanged);
    connect(featureTree_, &QListWidget::currentRowChanged, this, &RobotOsgSolidModelingDialog::onFeatureSelectionChanged);
    connect(depthSpin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &RobotOsgSolidModelingDialog::onDepthChanged);
    connect(filletSpin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &RobotOsgSolidModelingDialog::onFilletRadiusChanged);
    connect(chamferSpin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &RobotOsgSolidModelingDialog::onChamferDistanceChanged);
    connect(revolveAngleSpin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &RobotOsgSolidModelingDialog::onRevolveAngleChanged);
    connect(extrudeDirectionCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this]() {
        if (suppressUiUpdates_)
        {
            return;
        }
        RobotOcctPartDocument* document =
            occtWorkspace_->partStore().findDocument(activePartId_.toStdString());
        if (!document)
        {
            return;
        }
        if (auto* extrude = dynamic_cast<RobotOcctExtrudeFeature*>(document->findFeature(selectedFeatureId().toStdString())))
        {
            const int index = extrudeDirectionCombo_->currentIndex();
            extrude->setDirection(static_cast<RobotOcctExtrudeDirection>(index));
            onRebuild();
        }
    });
    connect(suppressButton_, &QPushButton::clicked, this, &RobotOsgSolidModelingDialog::onToggleSuppress);
    connect(lineToolButton, &QPushButton::clicked, this, [this]() {
        sketchEditor_->setTool(RobotOsgSketchEditorWidget::Tool::Line);
    });
    connect(rectToolButton, &QPushButton::clicked, this, [this]() {
        sketchEditor_->setTool(RobotOsgSketchEditorWidget::Tool::Rectangle);
    });
    connect(circleToolButton, &QPushButton::clicked, this, [this]() {
        sketchEditor_->setTool(RobotOsgSketchEditorWidget::Tool::Circle);
    });
    connect(viewportSketchButton_, &QPushButton::clicked, this, &RobotOsgSolidModelingDialog::onEnterViewportSketch);
    connect(enterSketchButton, &QPushButton::clicked, this, &RobotOsgSolidModelingDialog::onEnterSketchEdit);
    connect(applySketchButton, &QPushButton::clicked, this, &RobotOsgSolidModelingDialog::onApplySketch);
    connect(sketchEditor_, &RobotOsgSketchEditorWidget::sketchChanged, this, &RobotOsgSolidModelingDialog::onSketchChanged);
    connect(closeButton, &QPushButton::clicked, this, &QDialog::close);
}

void RobotOsgSolidModelingDialog::setSceneModels(const QList<RobotOsgModelInfo>& models)
{
    models_ = models;
    const QString previous = selectedModelId();
    modelCombo_->clear();
    for (const RobotOsgModelInfo& model : models_)
    {
        if (model.kind != RobotOsgModelKind::CadMesh)
        {
            continue;
        }
        modelCombo_->addItem(model.name.isEmpty() ? model.sourcePath : model.name, model.id);
    }
    if (modelCombo_->count() == 0)
    {
        modelCombo_->addItem(tr("（无 CAD 模型）"), QString());
    }
    const int index = modelCombo_->findData(previous);
    modelCombo_->setCurrentIndex(index >= 0 ? index : 0);
}

QString RobotOsgSolidModelingDialog::selectedModelId() const
{
    if (!linkedModelId_.isEmpty())
    {
        return linkedModelId_;
    }
    return modelCombo_ ? modelCombo_->currentData().toString() : QString();
}

QString RobotOsgSolidModelingDialog::activePartId() const
{
    return activePartId_;
}

QList<int> RobotOsgSolidModelingDialog::pendingEdgeIndices() const
{
    return pendingEdgeIndices_;
}

void RobotOsgSolidModelingDialog::exportSketchOverlayData(
    QList<QPair<QPointF, QPointF>>& lines,
    QList<QPair<QPointF, QPointF>>& rectangles,
    QList<QPair<QPointF, double>>& circles) const
{
    if (!sketchEditor_)
    {
        lines.clear();
        rectangles.clear();
        circles.clear();
        return;
    }
    lines = sketchEditor_->lines();
    rectangles = sketchEditor_->rectangles();
    circles = sketchEditor_->circles();
}

void RobotOsgSolidModelingDialog::setStatusText(const QString& text)
{
    if (statusLabel_)
    {
        statusLabel_->setText(text);
    }
}

void RobotOsgSolidModelingDialog::onBlankPartModelCreated(const QString& partId, const QString& modelId)
{
    activePartId_ = partId;
    linkedModelId_ = modelId;
    RobotOcctPartDocument* document =
        occtWorkspace_->partStore().findDocument(partId.toStdString());
    if (document)
    {
        document->setLinkedModelId(modelId.toStdString());
    }
    const int index = modelCombo_->findData(modelId);
    if (index >= 0)
    {
        modelCombo_->setCurrentIndex(index);
    }
    refreshFeatureTree();
    setStatusText(tr("空白零件已创建并关联场景模型"));
}

void RobotOsgSolidModelingDialog::onViewportSketchChanged()
{
    // 由 ViewerWidget 调用 applyViewportSketchData 传入视口数据
}

void RobotOsgSolidModelingDialog::applyViewportSketchData(
    const QList<QPair<QPointF, QPointF>>& lines,
    const QList<QPair<QPointF, QPointF>>& rectangles,
    const QList<QPair<QPointF, double>>& circles)
{
    sketchEditor_->loadFromSketchEntities(lines, rectangles, circles);
    syncSketchEditorToFeature();
    Q_EMIT syncViewportSketchOverlayRequested();
}

void RobotOsgSolidModelingDialog::onFacePlanePicked(
    double px, double py, double pz,
    double nx, double ny, double nz)
{
    ensurePartDocument();
    RobotOcctPartDocument* document =
        occtWorkspace_->partStore().findDocument(activePartId_.toStdString());
    if (!document)
    {
        return;
    }

    RobotOcctSketchPlane plane;
    plane.kind = RobotOcctSketchPlaneKind::FaceReference;
    plane.facePoint = gp_Pnt(px, py, pz);
    plane.faceNormal = gp_Vec(nx, ny, nz);
    RobotOcctSketchFeature* sketch = document->addSketch(plane);
    refreshFeatureTree();
    featureTree_->setCurrentRow(featureTree_->count() - 1);
    const gp_Ax3 placement = sketch->sketch().plane().resolvePlacement();
    Q_EMIT frameCustomSketchPlaneRequested(
        placement.Location().X(),
        placement.Location().Y(),
        placement.Location().Z(),
        placement.Direction().X(),
        placement.Direction().Y(),
        placement.Direction().Z(),
        placement.XDirection().X(),
        placement.XDirection().Y(),
        placement.XDirection().Z());
    Q_EMIT enterFacePickRequested(false);
    setStatusText(tr("已添加面参考草图：%1").arg(QString::fromUtf8(sketch->name().c_str())));
}

void RobotOsgSolidModelingDialog::onThreePointPlanePicked(
    double p1x, double p1y, double p1z,
    double p2x, double p2y, double p2z,
    double p3x, double p3y, double p3z)
{
    ensurePartDocument();
    RobotOcctPartDocument* document =
        occtWorkspace_->partStore().findDocument(activePartId_.toStdString());
    if (!document)
    {
        return;
    }

    RobotOcctSketchPlane plane;
    plane.kind = RobotOcctSketchPlaneKind::ThreePoint;
    plane.p1 = gp_Pnt(p1x, p1y, p1z);
    plane.p2 = gp_Pnt(p2x, p2y, p2z);
    plane.p3 = gp_Pnt(p3x, p3y, p3z);
    RobotOcctSketchFeature* sketch = document->addSketch(plane);
    refreshFeatureTree();
    featureTree_->setCurrentRow(featureTree_->count() - 1);
    const gp_Ax3 placement = plane.resolvePlacement();
    Q_EMIT frameCustomSketchPlaneRequested(
        placement.Location().X(),
        placement.Location().Y(),
        placement.Location().Z(),
        placement.Direction().X(),
        placement.Direction().Y(),
        placement.Direction().Z(),
        placement.XDirection().X(),
        placement.XDirection().Y(),
        placement.XDirection().Z());
    if (vertexPickActive_)
    {
        Q_EMIT enterVertexPickRequested(false);
        vertexPickActive_ = false;
    }
    else
    {
        Q_EMIT enterThreePointPlaneRequested(false);
    }
    setStatusText(tr("已添加三点定义草图：%1").arg(QString::fromUtf8(sketch->name().c_str())));
    if (pendingAutoViewportSketch_)
    {
        pendingAutoViewportSketch_ = false;
        activateViewportSketchTool(pendingViewportSketchTool_);
    }
}

void RobotOsgSolidModelingDialog::onEdgeIndexPicked(int edgeIndex)
{
    if (edgeIndex <= 0 || pendingEdgeIndices_.contains(edgeIndex))
    {
        return;
    }
    pendingEdgeIndices_.append(edgeIndex);
    edgePickLabel_->setText(tr("已选边: %1").arg(
        [&]() {
            QStringList labels;
            for (int index : pendingEdgeIndices_)
            {
                labels << QString::number(index);
            }
            return labels.join(", ");
        }()));
    setStatusText(tr("已添加边 #%1").arg(edgeIndex));
}

void RobotOsgSolidModelingDialog::ensurePartDocument()
{
    if (!activePartId_.isEmpty())
    {
        return;
    }
    activePartId_ = QUuid::createUuid().toString(QUuid::WithoutBraces);
    occtWorkspace_->partStore().createNewPart(activePartId_.toStdString());
}

RobotOcctSketchFeature* RobotOsgSolidModelingDialog::selectedSketchFeature()
{
    RobotOcctPartDocument* document =
        occtWorkspace_->partStore().findDocument(activePartId_.toStdString());
    if (!document)
    {
        return nullptr;
    }
    return dynamic_cast<RobotOcctSketchFeature*>(document->findFeature(selectedFeatureId().toStdString()));
}

QString RobotOsgSolidModelingDialog::selectedFeatureId() const
{
    if (!featureTree_ || !featureTree_->currentItem())
    {
        return QString();
    }
    return featureTree_->currentItem()->data(Qt::UserRole).toString();
}

int RobotOsgSolidModelingDialog::planeKindComboIndex(RobotOcctSketchPlaneKind kind) const
{
    switch (kind)
    {
    case RobotOcctSketchPlaneKind::StandardTop:
        return 1;
    case RobotOcctSketchPlaneKind::StandardRight:
        return 2;
    case RobotOcctSketchPlaneKind::FaceReference:
        return 3;
    case RobotOcctSketchPlaneKind::ThreePoint:
        return 4;
    default:
        return 0;
    }
}

void RobotOsgSolidModelingDialog::refreshFeatureTree()
{
    featureTree_->clear();
    RobotOcctPartDocument* document =
        occtWorkspace_->partStore().findDocument(activePartId_.toStdString());
    if (!document)
    {
        return;
    }

    for (const auto& feature : document->features())
    {
        if (!feature)
        {
            continue;
        }
        QString label = QString::fromUtf8(feature->name().c_str());
        if (feature->isSuppressed())
        {
            label += tr(" (抑制)");
        }
        auto* item = new QListWidgetItem(label);
        item->setData(Qt::UserRole, QString::fromUtf8(feature->id().c_str()));
        featureTree_->addItem(item);
    }
}

void RobotOsgSolidModelingDialog::refreshPropertyPanel()
{
    RobotOcctPartDocument* document =
        occtWorkspace_->partStore().findDocument(activePartId_.toStdString());
    if (!document)
    {
        propertyStack_->setCurrentIndex(0);
        sketchEditGroup_->setVisible(false);
        return;
    }

    const RobotOcctFeature* feature = document->findFeature(selectedFeatureId().toStdString());
    if (!feature)
    {
        propertyStack_->setCurrentIndex(0);
        sketchEditGroup_->setVisible(false);
        return;
    }

    suppressUiUpdates_ = true;
    switch (feature->kind())
    {
    case RobotOcctFeatureKind::Sketch:
        propertyStack_->setCurrentIndex(0);
        sketchEditGroup_->setVisible(true);
        syncPlaneComboFromSketch(dynamic_cast<const RobotOcctSketchFeature*>(feature));
        break;
    case RobotOcctFeatureKind::ExtrudeBoss:
    case RobotOcctFeatureKind::ExtrudeCut:
    {
        propertyStack_->setCurrentIndex(1);
        sketchEditGroup_->setVisible(false);
        if (const auto* extrude = dynamic_cast<const RobotOcctExtrudeFeature*>(feature))
        {
            depthSpin_->setValue(extrude->depth());
            extrudeDirectionCombo_->setCurrentIndex(static_cast<int>(extrude->direction()));
        }
        break;
    }
    case RobotOcctFeatureKind::Fillet:
        propertyStack_->setCurrentIndex(2);
        sketchEditGroup_->setVisible(false);
        if (const auto* fillet = dynamic_cast<const RobotOcctFilletFeature*>(feature))
        {
            filletSpin_->setValue(fillet->radius());
        }
        break;
    case RobotOcctFeatureKind::Chamfer:
        propertyStack_->setCurrentIndex(3);
        sketchEditGroup_->setVisible(false);
        if (const auto* chamfer = dynamic_cast<const RobotOcctChamferFeature*>(feature))
        {
            chamferSpin_->setValue(chamfer->distance());
        }
        break;
    case RobotOcctFeatureKind::RevolveBoss:
    case RobotOcctFeatureKind::RevolveCut:
        propertyStack_->setCurrentIndex(4);
        sketchEditGroup_->setVisible(false);
        if (const auto* revolve = dynamic_cast<const RobotOcctRevolveFeature*>(feature))
        {
            revolveAngleSpin_->setValue(revolve->angleDegrees());
        }
        break;
    default:
        propertyStack_->setCurrentIndex(0);
        sketchEditGroup_->setVisible(false);
        break;
    }
    suppressUiUpdates_ = false;
}

void RobotOsgSolidModelingDialog::syncPlaneComboFromSketch(const RobotOcctSketchFeature* sketchFeature)
{
    if (!sketchFeature || !sketchPlaneCombo_)
    {
        return;
    }
    sketchPlaneCombo_->setCurrentIndex(planeKindComboIndex(sketchFeature->sketch().plane().kind));
}

void RobotOsgSolidModelingDialog::syncSketchEditorFromSelection()
{
    RobotOcctSketchFeature* sketchFeature = selectedSketchFeature();
    if (!sketchFeature)
    {
        return;
    }

    QList<QPair<QPointF, QPointF>> lines;
    QList<QPair<QPointF, QPointF>> rectangles;
    QList<QPair<QPointF, double>> circles;

    for (const auto& entity : sketchFeature->sketch().entities())
    {
        if (entity.kind == RobotOcctSketchEntityKind::Line)
        {
            lines.append({
                QPointF(entity.line.x1, entity.line.y1),
                QPointF(entity.line.x2, entity.line.y2)});
        }
        else if (entity.kind == RobotOcctSketchEntityKind::Circle)
        {
            circles.append({
                QPointF(entity.circle.cx, entity.circle.cy),
                entity.circle.radius});
        }
    }

    sketchEditor_->loadFromSketchEntities(lines, rectangles, circles);
    syncViewportSketchFromEditor();
}

void RobotOsgSolidModelingDialog::syncSketchEditorToFeature()
{
    RobotOcctSketchFeature* sketchFeature = selectedSketchFeature();
    if (!sketchFeature)
    {
        return;
    }

    sketchFeature->sketch().clearEntities();
    for (const auto& line : sketchEditor_->lines())
    {
        sketchFeature->sketch().addLine(
            line.first.x(), line.first.y(),
            line.second.x(), line.second.y());
    }
    for (const auto& rect : sketchEditor_->rectangles())
    {
        sketchFeature->sketch().addRectangle(
            rect.first.x(), rect.first.y(),
            rect.second.x(), rect.second.y());
    }
    for (const auto& circle : sketchEditor_->circles())
    {
        sketchFeature->sketch().addCircle(circle.first.x(), circle.first.y(), circle.second);
    }
}

void RobotOsgSolidModelingDialog::syncViewportSketchFromEditor()
{
    Q_EMIT syncViewportSketchOverlayRequested();
}

void RobotOsgSolidModelingDialog::onModelChanged()
{
    linkedModelId_.clear();
    activePartId_.clear();
    refreshFeatureTree();
}

void RobotOsgSolidModelingDialog::onFeatureSelectionChanged()
{
    refreshPropertyPanel();
    syncSketchEditorFromSelection();
}

void RobotOsgSolidModelingDialog::onFeatureItemDoubleClicked(QListWidgetItem* item)
{
    if (!item)
    {
        return;
    }
    onRenameFeature();
}

void RobotOsgSolidModelingDialog::onNewPart()
{
    activePartId_ = QUuid::createUuid().toString(QUuid::WithoutBraces);
    linkedModelId_.clear();
    occtWorkspace_->partStore().createNewPart(activePartId_.toStdString());
    Q_EMIT blankPartRequested(activePartId_);
}

void RobotOsgSolidModelingDialog::onAttachImport()
{
    const QString modelId = modelCombo_->currentData().toString();
    if (modelId.isEmpty())
    {
        setStatusText(tr("请先选择 CAD 模型"));
        return;
    }

    RobotOcctEditableSolid* solid = occtWorkspace_->solidStore().findSolid(modelId.toStdString());
    if (!solid || !solid->isValid())
    {
        setStatusText(tr("所选模型没有可编辑 CAD 实体，请导入 STEP/IGES/BREP"));
        return;
    }

    activePartId_ = modelId + QStringLiteral("_part");
    linkedModelId_ = modelId;
    occtWorkspace_->partStore().attachImportPart(
        activePartId_.toStdString(),
        modelId.toStdString(),
        solid->shape());
    refreshFeatureTree();
    setStatusText(tr("已关联导入体为建模基体"));
}

void RobotOsgSolidModelingDialog::onAddSketch()
{
    ensurePartDocument();
    RobotOcctPartDocument* document =
        occtWorkspace_->partStore().findDocument(activePartId_.toStdString());
    if (!document)
    {
        return;
    }

    RobotOcctSketchFeature* sketch = document->addSketch(planeKindFromComboIndex(sketchPlaneCombo_->currentIndex()));
    refreshFeatureTree();
    featureTree_->setCurrentRow(featureTree_->count() - 1);
    setStatusText(tr("已添加草图：%1").arg(QString::fromUtf8(sketch->name().c_str())));
}

void RobotOsgSolidModelingDialog::onAddSketchOnFace()
{
    ensurePartDocument();
    Q_EMIT enterFacePickRequested(true);
    setStatusText(tr("请在视口中点击模型面以定义草图平面"));
}

void RobotOsgSolidModelingDialog::onAddSketchThreePoint()
{
    ensurePartDocument();
    Q_EMIT enterThreePointPlaneRequested(true);
    setStatusText(tr("请在视口中依次点击 3 个点定义草图平面"));
}

void RobotOsgSolidModelingDialog::onAddExtrudeBoss()
{
    ensurePartDocument();
    const QString sketchId = selectedFeatureId();
    RobotOcctPartDocument* document =
        occtWorkspace_->partStore().findDocument(activePartId_.toStdString());
    if (!document || sketchId.isEmpty())
    {
        setStatusText(tr("请先选择草图特征"));
        return;
    }
    RobotOcctExtrudeFeature* extrude =
        document->addExtrudeBoss(sketchId.toStdString(), depthSpin_->value());
    if (extrude)
    {
        extrude->setDirection(static_cast<RobotOcctExtrudeDirection>(currentExtrudeDirectionIndex()));
    }
    refreshFeatureTree();
    onRebuild();
}

void RobotOsgSolidModelingDialog::onAddExtrudeCut()
{
    ensurePartDocument();
    const QString sketchId = selectedFeatureId();
    RobotOcctPartDocument* document =
        occtWorkspace_->partStore().findDocument(activePartId_.toStdString());
    if (!document || sketchId.isEmpty())
    {
        setStatusText(tr("请先选择草图特征"));
        return;
    }
    RobotOcctExtrudeFeature* extrude =
        document->addExtrudeCut(sketchId.toStdString(), depthSpin_->value());
    if (extrude)
    {
        extrude->setDirection(static_cast<RobotOcctExtrudeDirection>(currentExtrudeDirectionIndex()));
    }
    refreshFeatureTree();
    onRebuild();
}

void RobotOsgSolidModelingDialog::onAddRevolveBoss()
{
    ensurePartDocument();
    const QString sketchId = selectedFeatureId();
    RobotOcctPartDocument* document =
        occtWorkspace_->partStore().findDocument(activePartId_.toStdString());
    if (!document || sketchId.isEmpty())
    {
        setStatusText(tr("请先选择草图特征"));
        return;
    }
    document->addRevolveBoss(sketchId.toStdString(), revolveAngleSpin_->value());
    refreshFeatureTree();
    onRebuild();
}

void RobotOsgSolidModelingDialog::onAddRevolveCut()
{
    ensurePartDocument();
    const QString sketchId = selectedFeatureId();
    RobotOcctPartDocument* document =
        occtWorkspace_->partStore().findDocument(activePartId_.toStdString());
    if (!document || sketchId.isEmpty())
    {
        setStatusText(tr("请先选择草图特征"));
        return;
    }
    document->addRevolveCut(sketchId.toStdString(), revolveAngleSpin_->value());
    refreshFeatureTree();
    onRebuild();
}

void RobotOsgSolidModelingDialog::onAddFillet()
{
    ensurePartDocument();
    RobotOcctPartDocument* document =
        occtWorkspace_->partStore().findDocument(activePartId_.toStdString());
    if (!document)
    {
        return;
    }
    std::vector<int> edges;
    for (int index : pendingEdgeIndices_)
    {
        edges.push_back(index);
    }
    document->addFillet(filletSpin_->value(), edges);
    pendingEdgeIndices_.clear();
    edgePickLabel_->setText(tr("已选边: 无"));
    refreshFeatureTree();
    onRebuild();
}

void RobotOsgSolidModelingDialog::onAddChamfer()
{
    ensurePartDocument();
    RobotOcctPartDocument* document =
        occtWorkspace_->partStore().findDocument(activePartId_.toStdString());
    if (!document)
    {
        return;
    }
    std::vector<int> edges;
    for (int index : pendingEdgeIndices_)
    {
        edges.push_back(index);
    }
    document->addChamfer(chamferSpin_->value(), edges);
    pendingEdgeIndices_.clear();
    edgePickLabel_->setText(tr("已选边: 无"));
    refreshFeatureTree();
    onRebuild();
}

void RobotOsgSolidModelingDialog::onRebuild()
{
    const QString modelId = selectedModelId();
    if (activePartId_.isEmpty())
    {
        setStatusText(tr("请先新建零件或关联导入体"));
        return;
    }
    Q_EMIT rebuildRequested(modelId.isEmpty() ? activePartId_ : modelId);
}

void RobotOsgSolidModelingDialog::onExportPart()
{
    const QString modelId = selectedModelId();
    if (modelId.isEmpty())
    {
        setStatusText(tr("请先选择或创建零件模型"));
        return;
    }
    Q_EMIT exportPartRequested(modelId);
}

void RobotOsgSolidModelingDialog::onDeleteFeature()
{
    const QString featureId = selectedFeatureId();
    if (featureId.isEmpty())
    {
        return;
    }
    RobotOcctPartDocument* document =
        occtWorkspace_->partStore().findDocument(activePartId_.toStdString());
    if (!document)
    {
        return;
    }
    if (!document->removeFeature(featureId.toStdString()))
    {
        return;
    }
    refreshFeatureTree();
    onRebuild();
}

void RobotOsgSolidModelingDialog::onMoveFeatureUp()
{
    const QString featureId = selectedFeatureId();
    RobotOcctPartDocument* document =
        occtWorkspace_->partStore().findDocument(activePartId_.toStdString());
    if (!document || featureId.isEmpty())
    {
        return;
    }
    if (document->moveFeatureUp(featureId.toStdString()))
    {
        refreshFeatureTree();
        onRebuild();
    }
}

void RobotOsgSolidModelingDialog::onMoveFeatureDown()
{
    const QString featureId = selectedFeatureId();
    RobotOcctPartDocument* document =
        occtWorkspace_->partStore().findDocument(activePartId_.toStdString());
    if (!document || featureId.isEmpty())
    {
        return;
    }
    if (document->moveFeatureDown(featureId.toStdString()))
    {
        refreshFeatureTree();
        onRebuild();
    }
}

void RobotOsgSolidModelingDialog::onRenameFeature()
{
    const QString featureId = selectedFeatureId();
    RobotOcctPartDocument* document =
        occtWorkspace_->partStore().findDocument(activePartId_.toStdString());
    if (!document || featureId.isEmpty())
    {
        return;
    }
    RobotOcctFeature* feature = document->findFeature(featureId.toStdString());
    if (!feature)
    {
        return;
    }
    bool ok = false;
    const QString newName = QInputDialog::getText(
        this,
        tr("重命名特征"),
        tr("新名称:"),
        QLineEdit::Normal,
        QString::fromUtf8(feature->name().c_str()),
        &ok);
    if (!ok || newName.trimmed().isEmpty())
    {
        return;
    }
    feature->setName(newName.trimmed().toStdString());
    refreshFeatureTree();
}

void RobotOsgSolidModelingDialog::onEnterViewportSketch()
{
    if (!selectedSketchFeature())
    {
        setStatusText(tr("请先选择草图特征"));
        return;
    }
    viewportSketchActive_ = !viewportSketchActive_;
    viewportSketchButton_->setText(viewportSketchActive_ ? tr("退出视口草图") : tr("视口草图"));
    Q_EMIT enterViewportSketchRequested(viewportSketchActive_);
    if (viewportSketchActive_)
    {
        onEnterSketchEdit();
        setStatusText(tr("视口草图模式：在 3D 视口中绘制"));
    }
}

void RobotOsgSolidModelingDialog::onEnterSketchEdit()
{
    if (const RobotOcctSketchFeature* sketch = selectedSketchFeature())
    {
        const RobotOcctSketchPlane& plane = sketch->sketch().plane();
        if (plane.kind == RobotOcctSketchPlaneKind::FaceReference ||
            plane.kind == RobotOcctSketchPlaneKind::ThreePoint)
        {
            const gp_Ax3 placement = plane.resolvePlacement();
            Q_EMIT frameCustomSketchPlaneRequested(
                placement.Location().X(),
                placement.Location().Y(),
                placement.Location().Z(),
                placement.Direction().X(),
                placement.Direction().Y(),
                placement.Direction().Z(),
                placement.XDirection().X(),
                placement.XDirection().Y(),
                placement.XDirection().Z());
            return;
        }
    }
    Q_EMIT frameSketchPlaneRequested(sketchPlaneCombo_->currentIndex());
}

void RobotOsgSolidModelingDialog::onApplySketch()
{
    syncSketchEditorToFeature();
    onRebuild();
}

void RobotOsgSolidModelingDialog::onSketchChanged()
{
    syncSketchEditorToFeature();
    syncViewportSketchFromEditor();
}

void RobotOsgSolidModelingDialog::onDepthChanged(double value)
{
    if (suppressUiUpdates_)
    {
        return;
    }
    RobotOcctPartDocument* document =
        occtWorkspace_->partStore().findDocument(activePartId_.toStdString());
    if (!document)
    {
        return;
    }
    if (auto* extrude = dynamic_cast<RobotOcctExtrudeFeature*>(document->findFeature(selectedFeatureId().toStdString())))
    {
        extrude->setDepth(value);
        onRebuild();
    }
}

void RobotOsgSolidModelingDialog::onFilletRadiusChanged(double value)
{
    if (suppressUiUpdates_)
    {
        return;
    }
    RobotOcctPartDocument* document =
        occtWorkspace_->partStore().findDocument(activePartId_.toStdString());
    if (!document)
    {
        return;
    }
    if (auto* fillet = dynamic_cast<RobotOcctFilletFeature*>(document->findFeature(selectedFeatureId().toStdString())))
    {
        fillet->setRadius(value);
        onRebuild();
    }
}

void RobotOsgSolidModelingDialog::onChamferDistanceChanged(double value)
{
    if (suppressUiUpdates_)
    {
        return;
    }
    RobotOcctPartDocument* document =
        occtWorkspace_->partStore().findDocument(activePartId_.toStdString());
    if (!document)
    {
        return;
    }
    if (auto* chamfer = dynamic_cast<RobotOcctChamferFeature*>(document->findFeature(selectedFeatureId().toStdString())))
    {
        chamfer->setDistance(value);
        onRebuild();
    }
}

void RobotOsgSolidModelingDialog::onRevolveAngleChanged(double value)
{
    if (suppressUiUpdates_)
    {
        return;
    }
    RobotOcctPartDocument* document =
        occtWorkspace_->partStore().findDocument(activePartId_.toStdString());
    if (!document)
    {
        return;
    }
    if (auto* revolve = dynamic_cast<RobotOcctRevolveFeature*>(document->findFeature(selectedFeatureId().toStdString())))
    {
        revolve->setAngleDegrees(value);
        onRebuild();
    }
}

void RobotOsgSolidModelingDialog::onToggleSuppress()
{
    RobotOcctPartDocument* document =
        occtWorkspace_->partStore().findDocument(activePartId_.toStdString());
    if (!document)
    {
        return;
    }
    if (RobotOcctFeature* feature = document->findFeature(selectedFeatureId().toStdString()))
    {
        feature->setSuppressed(!feature->isSuppressed());
        refreshFeatureTree();
        onRebuild();
    }
}

void RobotOsgSolidModelingDialog::onPickEdges()
{
    Q_EMIT enterEdgePickRequested(true);
    setStatusText(tr("边选择模式：点击模型边附近"));
}

void RobotOsgSolidModelingDialog::onClearPickedEdges()
{
    pendingEdgeIndices_.clear();
    edgePickLabel_->setText(tr("已选边: 无"));
}

void RobotOsgSolidModelingDialog::requestVertexSketchPlane()
{
    ensurePartDocument();
    pendingAutoViewportSketch_ = true;
    pendingViewportSketchTool_ = 0;
    vertexPickActive_ = true;
    Q_EMIT enterVertexPickRequested(true);
    setStatusText(tr("请在模型上依次点击 3 个顶点定义草图平面"));
}

void RobotOsgSolidModelingDialog::activateViewportSketchTool(int toolIndex)
{
    if (!selectedSketchFeature())
    {
        setStatusText(tr("请先建立或选择草图"));
        return;
    }

    pendingViewportSketchTool_ = toolIndex;
    if (!viewportSketchActive_)
    {
        viewportSketchActive_ = true;
        if (viewportSketchButton_)
        {
            viewportSketchButton_->setText(tr("退出视口草图"));
        }
        onEnterSketchEdit();
        Q_EMIT enterViewportSketchRequested(true);
    }

    if (sketchEditor_)
    {
        if (toolIndex == 0)
        {
            sketchEditor_->setTool(RobotOsgSketchEditorWidget::Tool::Line);
        }
        else if (toolIndex == 2)
        {
            sketchEditor_->setTool(RobotOsgSketchEditorWidget::Tool::Rectangle);
        }
        else if (toolIndex == 3)
        {
            sketchEditor_->setTool(RobotOsgSketchEditorWidget::Tool::Circle);
        }
    }

    setStatusText(tr("视口草图模式：在 3D 视口中绘制"));
}

void RobotOsgSolidModelingDialog::requestExtrudeBoss()
{
    onAddExtrudeBoss();
}

void RobotOsgSolidModelingDialog::requestExtrudeCut()
{
    onAddExtrudeCut();
}

void RobotOsgSolidModelingDialog::requestApplySketch()
{
    onApplySketch();
}

int RobotOsgSolidModelingDialog::currentExtrudeDirectionIndex() const
{
    return extrudeDirectionCombo_ ? extrudeDirectionCombo_->currentIndex() : 0;
}

void RobotOsgSolidModelingDialog::setExtrudeDirectionIndex(int index)
{
    if (extrudeDirectionCombo_ && index >= 0 && index < extrudeDirectionCombo_->count())
    {
        extrudeDirectionCombo_->setCurrentIndex(index);
    }
}

void RobotOsgSolidModelingDialog::showEvent(QShowEvent* event)
{
    QDialog::showEvent(event);
    Q_EMIT modelingModeActiveChanged(true);
}

void RobotOsgSolidModelingDialog::hideEvent(QHideEvent* event)
{
    QDialog::hideEvent(event);
    Q_EMIT modelingModeActiveChanged(false);
    Q_EMIT enterViewportSketchRequested(false);
    Q_EMIT enterFacePickRequested(false);
    Q_EMIT enterThreePointPlaneRequested(false);
    Q_EMIT enterEdgePickRequested(false);
    Q_EMIT enterVertexPickRequested(false);
}
