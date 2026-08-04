#include "ui/RobotOsgModelOperationDialog.h"

#include "ui/RobotOsgExcavationDefaults.h"

#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QRadioButton>
#include <QShowEvent>
#include <QVBoxLayout>

namespace
{
    RobotOsgFillDirectionMode fillDirectionFromComboIndex(int index)
    {
        switch (index)
        {
        case 1: return RobotOsgFillDirectionMode::AgainstSurfaceNormal;
        case 2: return RobotOsgFillDirectionMode::WorldPositiveZ;
        case 3: return RobotOsgFillDirectionMode::WorldNegativeZ;
        case 4: return RobotOsgFillDirectionMode::WorldPositiveX;
        case 5: return RobotOsgFillDirectionMode::WorldNegativeX;
        case 6: return RobotOsgFillDirectionMode::WorldPositiveY;
        case 7: return RobotOsgFillDirectionMode::WorldNegativeY;
        case 0:
        default:
            return RobotOsgFillDirectionMode::AlongSurfaceNormal;
        }
    }
}

RobotOsgModelOperationDialog::RobotOsgModelOperationDialog(QWidget* parent)
    : QDialog(parent)
{
    setWindowTitle(tr("模型操作"));
    setModal(false);
    resize(480, 560);
    setupUi();
    updateParameterLabels();
    updateFillDirectionVisibility();
    updateSpecialToolVisibility();
}

void RobotOsgModelOperationDialog::setupUi()
{
    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setSpacing(10);

    auto* hintLabel = new QLabel(tr("选择模型后移动鼠标预览操作区域。几何工具会修改 CAD 实体；视觉挖洞仅改变显示效果。"));
    hintLabel->setWordWrap(true);
    rootLayout->addWidget(hintLabel);

    auto* modelLayout = new QHBoxLayout;
    modelLayout->addWidget(new QLabel(tr("操作模型:")));
    modelCombo_ = new QComboBox;
    modelCombo_->setMinimumWidth(220);
    modelLayout->addWidget(modelCombo_, 1);
    rootLayout->addLayout(modelLayout);

    auto* toolGroup = new QGroupBox(tr("几何工具"));
    auto* toolLayout = new QVBoxLayout(toolGroup);
    circularToolRadio_ = new QRadioButton(tr("圆形挖槽"));
    circularToolRadio_->setChecked(true);
    fillToolRadio_ = new QRadioButton(tr("圆形填充"));
    boxToolRadio_ = new QRadioButton(tr("盒形切除"));
    toolLayout->addWidget(circularToolRadio_);
    toolLayout->addWidget(fillToolRadio_);
    toolLayout->addWidget(boxToolRadio_);
    rootLayout->addWidget(toolGroup);

    auto* specialGroup = new QGroupBox(tr("特殊功能"));
    auto* specialLayout = new QVBoxLayout(specialGroup);
    visualHoleToolRadio_ = new QRadioButton(tr("视觉挖洞（贴花 + 着色）"));
    specialLayout->addWidget(visualHoleToolRadio_);
    rootLayout->addWidget(specialGroup);

    fillDirectionGroup_ = new QGroupBox(tr("填充方向"));
    auto* fillDirectionLayout = new QFormLayout(fillDirectionGroup_);
    fillDirectionCombo_ = new QComboBox;
    fillDirectionCombo_->addItem(tr("沿表面法向（向内）"));
    fillDirectionCombo_->addItem(tr("沿表面法向（向外）"));
    fillDirectionCombo_->addItem(tr("世界 +Z"));
    fillDirectionCombo_->addItem(tr("世界 -Z"));
    fillDirectionCombo_->addItem(tr("世界 +X"));
    fillDirectionCombo_->addItem(tr("世界 -X"));
    fillDirectionCombo_->addItem(tr("世界 +Y"));
    fillDirectionCombo_->addItem(tr("世界 -Y"));
    fillDirectionLayout->addRow(tr("方向:"), fillDirectionCombo_);
    rootLayout->addWidget(fillDirectionGroup_);

    auto* modeGroup = new QGroupBox(tr("交互模式"));
    auto* modeLayout = new QVBoxLayout(modeGroup);
    clickModeRadio_ = new QRadioButton(tr("单击操作"));
    longPressModeRadio_ = new QRadioButton(tr("长按连续操作"));
    clickModeRadio_->setChecked(true);
    modeLayout->addWidget(clickModeRadio_);
    modeLayout->addWidget(longPressModeRadio_);
    rootLayout->addWidget(modeGroup);

    auto* paramGroup = new QGroupBox(tr("参数"));
    auto* paramLayout = new QFormLayout(paramGroup);
    primaryParamLabel_ = new QLabel(tr("半径 R:"));
    radiusSpin_ = new QDoubleSpinBox;
    radiusSpin_->setDecimals(4);
    radiusSpin_->setRange(0.0001, 1.0e6);
    radiusSpin_->setSingleStep(0.1);
    depthSpin_ = new QDoubleSpinBox;
    depthSpin_->setDecimals(4);
    depthSpin_->setRange(0.0001, 1.0e6);
    depthSpin_->setSingleStep(0.1);
    paramLayout->addRow(primaryParamLabel_, radiusSpin_);
    paramLayout->addRow(tr("深度 H:"), depthSpin_);
    rootLayout->addWidget(paramGroup);

    auto* ioLayout = new QHBoxLayout;
    exportStepButton_ = new QPushButton(tr("导出 STEP"));
    exportStlButton_ = new QPushButton(tr("导出 STL"));
    restoreImportButton_ = new QPushButton(tr("恢复导入状态"));
    clearVisualHolesButton_ = new QPushButton(tr("清除视觉挖洞"));
    ioLayout->addWidget(exportStepButton_);
    ioLayout->addWidget(exportStlButton_);
    ioLayout->addWidget(restoreImportButton_);
    ioLayout->addWidget(clearVisualHolesButton_);
    rootLayout->addLayout(ioLayout);

    statusLabel_ = new QLabel(tr("就绪"));
    statusLabel_->setWordWrap(true);
    rootLayout->addWidget(statusLabel_);

    auto* actionLayout = new QHBoxLayout;
    actionLayout->addStretch();
    auto* closeButton = new QPushButton(tr("关闭"));
    actionLayout->addWidget(closeButton);
    rootLayout->addLayout(actionLayout);

    connect(modelCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &RobotOsgModelOperationDialog::onModelChanged);
    connect(circularToolRadio_, &QRadioButton::toggled, this, &RobotOsgModelOperationDialog::onToolChanged);
    connect(fillToolRadio_, &QRadioButton::toggled, this, &RobotOsgModelOperationDialog::onToolChanged);
    connect(boxToolRadio_, &QRadioButton::toggled, this, &RobotOsgModelOperationDialog::onToolChanged);
    connect(visualHoleToolRadio_, &QRadioButton::toggled, this, &RobotOsgModelOperationDialog::onToolChanged);
    connect(fillDirectionCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &RobotOsgModelOperationDialog::onFillDirectionChanged);
    connect(radiusSpin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &RobotOsgModelOperationDialog::onParameterChanged);
    connect(depthSpin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &RobotOsgModelOperationDialog::onParameterChanged);
    connect(clickModeRadio_, &QRadioButton::toggled, this, &RobotOsgModelOperationDialog::onModeChanged);
    connect(longPressModeRadio_, &QRadioButton::toggled, this, &RobotOsgModelOperationDialog::onModeChanged);
    connect(exportStepButton_, &QPushButton::clicked, this, &RobotOsgModelOperationDialog::onExportStep);
    connect(exportStlButton_, &QPushButton::clicked, this, &RobotOsgModelOperationDialog::onExportStl);
    connect(restoreImportButton_, &QPushButton::clicked, this, &RobotOsgModelOperationDialog::onRestoreImport);
    connect(clearVisualHolesButton_, &QPushButton::clicked, this, &RobotOsgModelOperationDialog::onClearVisualHoles);
    connect(closeButton, &QPushButton::clicked, this, &QDialog::close);
}

void RobotOsgModelOperationDialog::setSceneModels(const QList<RobotOsgModelInfo>& models)
{
    models_ = models;
    refreshModelList();
    updateEditableState();
    refreshParameterDefaults();
    Q_EMIT operationConfigChanged();
}

bool RobotOsgModelOperationDialog::isModelEligibleForCurrentTool(const RobotOsgModelInfo& model) const
{
    if (selectedToolType() == RobotOsgModelEditTool::VisualHole)
    {
        return model.kind == RobotOsgModelKind::CadMesh;
    }
    return model.hasEditableSolid;
}

void RobotOsgModelOperationDialog::refreshModelList()
{
    const QString previousId = selectedModelId();
    modelCombo_->clear();

    for (const RobotOsgModelInfo& model : models_)
    {
        if (!isModelEligibleForCurrentTool(model))
        {
            continue;
        }

        const QString label = model.name.isEmpty() ? model.sourcePath : model.name;
        modelCombo_->addItem(label, model.id);
    }

    if (modelCombo_->count() == 0)
    {
        if (selectedToolType() == RobotOsgModelEditTool::VisualHole)
        {
            modelCombo_->addItem(tr("（无 CAD 网格模型）"), QString());
        }
        else
        {
            modelCombo_->addItem(tr("（无 CAD 实体模型）"), QString());
        }
    }

    const int restoreIndex = modelCombo_->findData(previousId);
    modelCombo_->setCurrentIndex(restoreIndex >= 0 ? restoreIndex : 0);
}

QString RobotOsgModelOperationDialog::selectedModelId() const
{
    if (!modelCombo_ || modelCombo_->currentIndex() < 0)
    {
        return QString();
    }
    return modelCombo_->currentData().toString();
}

double RobotOsgModelOperationDialog::radius() const
{
    return radiusSpin_ ? radiusSpin_->value() : 0.0;
}

double RobotOsgModelOperationDialog::depth() const
{
    return depthSpin_ ? depthSpin_->value() : 0.0;
}

bool RobotOsgModelOperationDialog::isLongPressMode() const
{
    return longPressModeRadio_ && longPressModeRadio_->isChecked();
}

RobotOsgModelEditTool RobotOsgModelOperationDialog::selectedToolType() const
{
    if (visualHoleToolRadio_ && visualHoleToolRadio_->isChecked())
    {
        return RobotOsgModelEditTool::VisualHole;
    }
    if (fillToolRadio_ && fillToolRadio_->isChecked())
    {
        return RobotOsgModelEditTool::CircularFill;
    }
    if (boxToolRadio_ && boxToolRadio_->isChecked())
    {
        return RobotOsgModelEditTool::BoxCut;
    }
    return RobotOsgModelEditTool::CircularExcavation;
}

RobotOsgFillDirectionMode RobotOsgModelOperationDialog::selectedFillDirectionMode() const
{
    if (!fillDirectionCombo_)
    {
        return RobotOsgFillDirectionMode::AlongSurfaceNormal;
    }
    return fillDirectionFromComboIndex(fillDirectionCombo_->currentIndex());
}

void RobotOsgModelOperationDialog::setStatusText(const QString& text)
{
    if (statusLabel_)
    {
        statusLabel_->setText(text);
    }
}

void RobotOsgModelOperationDialog::setCutBusy(bool busy)
{
    const bool hasModel = !selectedModelId().isEmpty();
    const RobotOsgModelInfo info = selectedModelInfo();
    const bool hasSolid = info.hasEditableSolid;

    if (modelCombo_)
    {
        modelCombo_->setEnabled(!busy && modelCombo_->count() > 0
            && modelCombo_->currentData().toString() != QString());
    }
    if (radiusSpin_)
    {
        radiusSpin_->setEnabled(!busy && hasModel);
    }
    if (depthSpin_)
    {
        depthSpin_->setEnabled(!busy && hasModel);
    }
    if (fillDirectionCombo_)
    {
        fillDirectionCombo_->setEnabled(!busy && hasModel && selectedToolType() == RobotOsgModelEditTool::CircularFill);
    }
    if (circularToolRadio_)
    {
        circularToolRadio_->setEnabled(!busy && hasModel);
    }
    if (fillToolRadio_)
    {
        fillToolRadio_->setEnabled(!busy && hasModel);
    }
    if (boxToolRadio_)
    {
        boxToolRadio_->setEnabled(!busy && hasModel);
    }
    if (visualHoleToolRadio_)
    {
        visualHoleToolRadio_->setEnabled(!busy && hasModel);
    }
    if (clickModeRadio_)
    {
        clickModeRadio_->setEnabled(!busy && hasModel);
    }
    if (longPressModeRadio_)
    {
        longPressModeRadio_->setEnabled(!busy && hasModel);
    }
    if (exportStepButton_)
    {
        exportStepButton_->setEnabled(!busy && hasSolid);
    }
    if (exportStlButton_)
    {
        exportStlButton_->setEnabled(!busy && hasSolid);
    }
    if (restoreImportButton_)
    {
        restoreImportButton_->setEnabled(!busy && hasSolid);
    }
    if (clearVisualHolesButton_)
    {
        clearVisualHolesButton_->setEnabled(!busy && hasModel
            && selectedToolType() == RobotOsgModelEditTool::VisualHole);
    }
}

RobotOsgModelInfo RobotOsgModelOperationDialog::selectedModelInfo() const
{
    const QString modelId = selectedModelId();
    for (const RobotOsgModelInfo& model : models_)
    {
        if (model.id == modelId)
        {
            return model;
        }
    }
    return RobotOsgModelInfo::empty();
}

void RobotOsgModelOperationDialog::refreshParameterDefaults()
{
    const RobotOsgModelInfo info = selectedModelInfo();
    if (!info.isValid())
    {
        return;
    }

    suppressParameterSignals_ = true;
    if (selectedToolType() == RobotOsgModelEditTool::BoxCut)
    {
        radiusSpin_->setValue(robotOsgExcavationDefaultBoxWidth(info));
    }
    else
    {
        radiusSpin_->setValue(robotOsgExcavationDefaultRadius(info));
    }
    depthSpin_->setValue(robotOsgExcavationDefaultDepth(info));
    suppressParameterSignals_ = false;
}

void RobotOsgModelOperationDialog::updateParameterLabels()
{
    if (!primaryParamLabel_)
    {
        return;
    }

    if (selectedToolType() == RobotOsgModelEditTool::BoxCut)
    {
        primaryParamLabel_->setText(tr("边长 W:"));
    }
    else
    {
        primaryParamLabel_->setText(tr("半径 R:"));
    }
}

void RobotOsgModelOperationDialog::updateFillDirectionVisibility()
{
    const bool showFillDirection = selectedToolType() == RobotOsgModelEditTool::CircularFill;
    if (fillDirectionGroup_)
    {
        fillDirectionGroup_->setVisible(showFillDirection);
    }
}

void RobotOsgModelOperationDialog::updateSpecialToolVisibility()
{
    if (clearVisualHolesButton_)
    {
        clearVisualHolesButton_->setVisible(selectedToolType() == RobotOsgModelEditTool::VisualHole);
    }
}

void RobotOsgModelOperationDialog::updateEditableState()
{
    const bool hasModel = !selectedModelId().isEmpty();
    const RobotOsgModelInfo info = selectedModelInfo();
    const bool hasSolid = info.hasEditableSolid;

    modelCombo_->setEnabled(modelCombo_->count() > 0 && modelCombo_->currentData().toString() != QString());
    circularToolRadio_->setEnabled(hasModel);
    fillToolRadio_->setEnabled(hasModel);
    boxToolRadio_->setEnabled(hasModel);
    visualHoleToolRadio_->setEnabled(hasModel);
    clickModeRadio_->setEnabled(hasModel);
    longPressModeRadio_->setEnabled(hasModel);
    radiusSpin_->setEnabled(hasModel);
    depthSpin_->setEnabled(hasModel);
    fillDirectionCombo_->setEnabled(hasModel && selectedToolType() == RobotOsgModelEditTool::CircularFill);
    exportStepButton_->setEnabled(hasSolid);
    exportStlButton_->setEnabled(hasSolid);
    restoreImportButton_->setEnabled(hasSolid);
    clearVisualHolesButton_->setEnabled(hasModel && selectedToolType() == RobotOsgModelEditTool::VisualHole);

    if (!hasModel)
    {
        if (selectedToolType() == RobotOsgModelEditTool::VisualHole)
        {
            statusLabel_->setText(tr("请导入 CAD 网格模型后使用视觉挖洞。"));
        }
        else
        {
            statusLabel_->setText(tr("请导入 STEP/IGES/BREP 实体模型后再使用几何操作。"));
        }
    }
    else if (selectedToolType() == RobotOsgModelEditTool::VisualHole)
    {
        statusLabel_->setText(tr("视觉挖洞：仅改变显示，不修改 CAD 实体，导出文件不含挖洞效果。"));
    }
    else if (isLongPressMode())
    {
        statusLabel_->setText(tr("长按模式：按住约 0.4 秒后连续操作，拖动可改变位置。"));
    }
    else
    {
        statusLabel_->setText(tr("单击模式：在模型表面单击执行操作，鼠标悬停可预览。"));
    }
}

void RobotOsgModelOperationDialog::onModelChanged()
{
    refreshParameterDefaults();
    updateEditableState();
    Q_EMIT operationConfigChanged();
}

void RobotOsgModelOperationDialog::onParameterChanged()
{
    if (suppressParameterSignals_)
    {
        return;
    }

    Q_EMIT operationConfigChanged();
}

void RobotOsgModelOperationDialog::onToolChanged()
{
    const auto* radio = qobject_cast<QRadioButton*>(sender());
    if (radio && !radio->isChecked())
    {
        return;
    }

    refreshModelList();
    updateParameterLabels();
    updateFillDirectionVisibility();
    updateSpecialToolVisibility();
    refreshParameterDefaults();
    updateEditableState();
    Q_EMIT operationConfigChanged();
}

void RobotOsgModelOperationDialog::onFillDirectionChanged()
{
    Q_EMIT operationConfigChanged();
}

void RobotOsgModelOperationDialog::onModeChanged()
{
    updateEditableState();
    Q_EMIT operationConfigChanged();
}

void RobotOsgModelOperationDialog::onExportStep()
{
    const QString modelId = selectedModelId();
    if (!modelId.isEmpty())
    {
        Q_EMIT exportStepRequested(modelId);
    }
}

void RobotOsgModelOperationDialog::onExportStl()
{
    const QString modelId = selectedModelId();
    if (!modelId.isEmpty())
    {
        Q_EMIT exportStlRequested(modelId);
    }
}

void RobotOsgModelOperationDialog::onRestoreImport()
{
    const QString modelId = selectedModelId();
    if (!modelId.isEmpty())
    {
        Q_EMIT restoreImportRequested(modelId);
    }
}

void RobotOsgModelOperationDialog::onClearVisualHoles()
{
    const QString modelId = selectedModelId();
    if (!modelId.isEmpty())
    {
        Q_EMIT clearVisualHolesRequested(modelId);
    }
}

void RobotOsgModelOperationDialog::showEvent(QShowEvent* event)
{
    QDialog::showEvent(event);
    Q_EMIT operationModeActiveChanged(true);
    Q_EMIT operationConfigChanged();
}

void RobotOsgModelOperationDialog::hideEvent(QHideEvent* event)
{
    QDialog::hideEvent(event);
    Q_EMIT operationModeActiveChanged(false);
}
