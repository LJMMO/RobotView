#include "ui/RobotTrajectoryPlanningPanel.h"

#include "data/RobotDataManager.h"
#include "model/RobotPointCloudModel.h"
#include "model/RobotSceneModel.h"

#include <QCheckBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QSpinBox>
#include <QTreeWidget>
#include <QTreeWidgetItem>
#include <QVBoxLayout>

namespace
{
constexpr int kRoleModelId = Qt::UserRole + 1;
constexpr int kRoleBlockIndex = Qt::UserRole + 2;
}

RobotTrajectoryPlanningPanel::RobotTrajectoryPlanningPanel(QWidget* parent)
    : QWidget(parent)
{
    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(8, 8, 8, 8);
    root->setSpacing(8);

    auto* title = new QLabel(tr("轨迹规划"), this);
    QFont titleFont = title->font();
    titleFont.setBold(true);
    title->setFont(titleFont);
    root->addWidget(title);

    auto* tip = new QLabel(
        tr("选择特征块后，可估计法向、计算相对高度、显示相机视线，或导出特征点云 PLY。"),
        this);
    tip->setWordWrap(true);
    tip->setStyleSheet(QStringLiteral("color: #666;"));
    root->addWidget(tip);

    auto* cloudGroup = new QGroupBox(tr("点云来源"), this);
    auto* cloudLayout = new QVBoxLayout(cloudGroup);
    cloudTree_ = new QTreeWidget(cloudGroup);
    cloudTree_->setHeaderHidden(true);
    cloudTree_->setMinimumHeight(140);
    cloudLayout->addWidget(cloudTree_);
    auto* refreshRow = new QHBoxLayout;
    auto* refreshButton = new QPushButton(tr("刷新列表"), cloudGroup);
    refreshRow->addStretch();
    refreshRow->addWidget(refreshButton);
    cloudLayout->addLayout(refreshRow);
    showSightLinesCheck_ = new QCheckBox(tr("选中特征时显示相机视线"), cloudGroup);
    showSightLinesCheck_->setChecked(true);
    cloudLayout->addWidget(showSightLinesCheck_);
    root->addWidget(cloudGroup);

    auto* normalGroup = new QGroupBox(tr("法向估计"), this);
    auto* form = new QFormLayout(normalGroup);

    kSearchSpin_ = new QSpinBox(normalGroup);
    kSearchSpin_->setRange(5, 200);
    kSearchSpin_->setValue(20);
    form->addRow(tr("K 邻域"), kSearchSpin_);

    useRadiusCheck_ = new QCheckBox(tr("改用半径搜索"), normalGroup);
    form->addRow(QString(), useRadiusCheck_);

    radiusSpin_ = new QDoubleSpinBox(normalGroup);
    radiusSpin_->setRange(0.001, 0.100);
    radiusSpin_->setDecimals(3);
    radiusSpin_->setSingleStep(0.001);
    radiusSpin_->setValue(0.010);
    radiusSpin_->setSuffix(tr(" m"));
    radiusSpin_->setEnabled(false);
    form->addRow(tr("搜索半径"), radiusSpin_);

    orientViewpointCheck_ = new QCheckBox(tr("法向朝向视点（相机原点）"), normalGroup);
    orientViewpointCheck_->setChecked(true);
    form->addRow(QString(), orientViewpointCheck_);

    flipNormalCheck_ = new QCheckBox(tr("翻转法向"), normalGroup);
    form->addRow(QString(), flipNormalCheck_);

    root->addWidget(normalGroup);

    auto* computeButton = new QPushButton(tr("计算点云法向量"), this);
    root->addWidget(computeButton);

    auto* heightGroup = new QGroupBox(tr("特征相对高度"), this);
    auto* heightForm = new QFormLayout(heightGroup);
    heightNeighborhoodRadiusSpin_ = new QDoubleSpinBox(heightGroup);
    heightNeighborhoodRadiusSpin_->setRange(0.002, 0.200);
    heightNeighborhoodRadiusSpin_->setDecimals(3);
    heightNeighborhoodRadiusSpin_->setSingleStep(0.001);
    heightNeighborhoodRadiusSpin_->setValue(0.015);
    heightNeighborhoodRadiusSpin_->setSuffix(tr(" m"));
    heightForm->addRow(tr("本体邻域半径"), heightNeighborhoodRadiusSpin_);

    heightResultLabel_ = new QLabel(tr("尚未计算"), heightGroup);
    heightResultLabel_->setWordWrap(true);
    heightForm->addRow(tr("结果"), heightResultLabel_);
    root->addWidget(heightGroup);

    auto* heightButton = new QPushButton(tr("计算特征高度"), this);
    root->addWidget(heightButton);

    auto* exportButton = new QPushButton(tr("导出特征点云 PLY..."), this);
    root->addWidget(exportButton);

    statusLabel_ = new QLabel(tr("请选择点云（整体或特征块）"), this);
    statusLabel_->setWordWrap(true);
    root->addWidget(statusLabel_);
    root->addStretch();

    connect(refreshButton, &QPushButton::clicked, this, &RobotTrajectoryPlanningPanel::onRefreshClicked);
    connect(computeButton, &QPushButton::clicked, this, &RobotTrajectoryPlanningPanel::onComputeNormalsClicked);
    connect(
        heightButton,
        &QPushButton::clicked,
        this,
        &RobotTrajectoryPlanningPanel::onComputeFeatureHeightClicked);
    connect(
        exportButton,
        &QPushButton::clicked,
        this,
        &RobotTrajectoryPlanningPanel::onExportFeatureCloudClicked);
    connect(
        cloudTree_,
        &QTreeWidget::currentItemChanged,
        this,
        [this](QTreeWidgetItem*, QTreeWidgetItem*) {
            onCloudTreeSelectionChanged();
        });
    connect(
        showSightLinesCheck_,
        &QCheckBox::toggled,
        this,
        &RobotTrajectoryPlanningPanel::onShowSightLinesToggled);
    connect(useRadiusCheck_, &QCheckBox::toggled, this, [this](bool on) {
        if (kSearchSpin_)
        {
            kSearchSpin_->setEnabled(!on);
        }
        if (radiusSpin_)
        {
            radiusSpin_->setEnabled(on);
        }
    });
}

void RobotTrajectoryPlanningPanel::setDataManager(RobotDataManager* manager)
{
    dataManager_ = manager;
    refreshPointCloudList();
}

void RobotTrajectoryPlanningPanel::setFeatureHeightResultText(const QString& text)
{
    if (heightResultLabel_)
    {
        heightResultLabel_->setText(text);
    }
}

void RobotTrajectoryPlanningPanel::refreshPointCloudList()
{
    if (!cloudTree_)
    {
        return;
    }
    cloudTree_->clear();
    if (!dataManager_)
    {
        setStatus(tr("数据管理器未就绪"));
        return;
    }

    const auto sceneModels = dataManager_->sceneModels();
    int cloudCount = 0;
    for (const auto& sceneModel : sceneModels)
    {
        auto* pointCloud = dynamic_cast<RobotPointCloudModel*>(sceneModel.get());
        if (!pointCloud)
        {
            continue;
        }
        ++cloudCount;

        auto* rootItem = new QTreeWidgetItem(cloudTree_);
        const QString normalTag = pointCloud->cloud().hasNormals()
            ? tr("，已有法向")
            : QString();
        rootItem->setText(
            0,
            tr("%1（全部 %2 点%3）")
                .arg(pointCloud->name())
                .arg(pointCloud->cloud().pointCount())
                .arg(normalTag));
        rootItem->setData(0, kRoleModelId, pointCloud->id());
        rootItem->setData(0, kRoleBlockIndex, -1);

        auto* wholeItem = new QTreeWidgetItem(rootItem);
        wholeItem->setText(0, tr("整体点云"));
        wholeItem->setData(0, kRoleModelId, pointCloud->id());
        wholeItem->setData(0, kRoleBlockIndex, -1);

        const auto& blocks = pointCloud->featureBlocks();
        for (int index = 0; index < static_cast<int>(blocks.size()); ++index)
        {
            auto* blockItem = new QTreeWidgetItem(rootItem);
            const auto& block = blocks[static_cast<size_t>(index)];
            QString extra;
            if (block.cloud.hasNormals())
            {
                extra += tr("，已有法向");
            }
            if (block.hasRelativeHeight)
            {
                extra += tr("，高 %1 mm").arg(block.relativeHeightMeters * 1000.0, 0, 'f', 2);
            }
            blockItem->setText(
                0,
                tr("%1（%2 点%3）")
                    .arg(block.label)
                    .arg(block.cloud.pointCount())
                    .arg(extra));
            blockItem->setData(0, kRoleModelId, pointCloud->id());
            blockItem->setData(0, kRoleBlockIndex, index);
        }
        rootItem->setExpanded(true);
    }

    if (cloudCount == 0)
    {
        setStatus(tr("场景中无点云，请先运行 YOLO 或导入点云"));
    }
    else
    {
        setStatus(tr("已列出 %1 个点云模型").arg(cloudCount));
    }
}

void RobotTrajectoryPlanningPanel::onRefreshClicked()
{
    refreshPointCloudList();
}

void RobotTrajectoryPlanningPanel::onComputeNormalsClicked()
{
    const Selection selection = currentSelection();
    if (!selection.valid)
    {
        setStatus(tr("请先选择整体点云或特征块"));
        return;
    }
    Q_EMIT computeNormalsRequested(selection.modelId, selection.blockIndex, currentNormalParams());
}

void RobotTrajectoryPlanningPanel::onComputeFeatureHeightClicked()
{
    const Selection selection = currentSelection();
    if (!selection.valid)
    {
        setStatus(tr("请先选择特征块"));
        return;
    }
    if (selection.blockIndex < 0)
    {
        setStatus(tr("请选择某个特征块（不能选整体点云）"));
        return;
    }
    Q_EMIT computeFeatureHeightRequested(
        selection.modelId,
        selection.blockIndex,
        currentHeightParams());
}

void RobotTrajectoryPlanningPanel::onExportFeatureCloudClicked()
{
    const Selection selection = currentSelection();
    if (!selection.valid)
    {
        setStatus(tr("请先选择特征块"));
        return;
    }
    if (selection.blockIndex < 0)
    {
        setStatus(tr("请选择某个特征块（不能选整体点云）"));
        return;
    }
    Q_EMIT exportFeatureCloudRequested(selection.modelId, selection.blockIndex);
}

void RobotTrajectoryPlanningPanel::onCloudTreeSelectionChanged()
{
    emitFeatureSightLinesForCurrentSelection();
}

void RobotTrajectoryPlanningPanel::onShowSightLinesToggled(bool)
{
    emitFeatureSightLinesForCurrentSelection();
}

void RobotTrajectoryPlanningPanel::emitFeatureSightLinesForCurrentSelection()
{
    const bool enabled = showSightLinesCheck_ && showSightLinesCheck_->isChecked();
    const Selection selection = currentSelection();
    if (!enabled || !selection.valid || selection.blockIndex < 0)
    {
        Q_EMIT featureSightLinesRequested(QString(), -1, false);
        return;
    }
    Q_EMIT featureSightLinesRequested(selection.modelId, selection.blockIndex, true);
}

RobotTrajectoryPlanningPanel::Selection RobotTrajectoryPlanningPanel::currentSelection() const
{
    Selection selection;
    if (!cloudTree_)
    {
        return selection;
    }
    QTreeWidgetItem* item = cloudTree_->currentItem();
    if (!item)
    {
        return selection;
    }
    selection.modelId = item->data(0, kRoleModelId).toString();
    selection.blockIndex = item->data(0, kRoleBlockIndex).toInt();
    selection.valid = !selection.modelId.isEmpty();
    return selection;
}

RobotPointCloudNormalEstimateParams RobotTrajectoryPlanningPanel::currentNormalParams() const
{
    RobotPointCloudNormalEstimateParams params;
    const bool useRadius = useRadiusCheck_ && useRadiusCheck_->isChecked();
    params.kSearch = useRadius ? 0 : (kSearchSpin_ ? kSearchSpin_->value() : 20);
    params.radiusMeters = radiusSpin_ ? radiusSpin_->value() : 0.01;
    params.flipNormals = flipNormalCheck_ && flipNormalCheck_->isChecked();
    params.orientTowardViewpoint = !orientViewpointCheck_ || orientViewpointCheck_->isChecked();
    return params;
}

RobotFeatureRelativeHeightParams RobotTrajectoryPlanningPanel::currentHeightParams() const
{
    RobotFeatureRelativeHeightParams params;
    params.neighborhoodRadiusMeters =
        heightNeighborhoodRadiusSpin_ ? heightNeighborhoodRadiusSpin_->value() : 0.015;
    return params;
}

void RobotTrajectoryPlanningPanel::setStatus(const QString& text)
{
    if (statusLabel_)
    {
        statusLabel_->setText(text);
    }
}
