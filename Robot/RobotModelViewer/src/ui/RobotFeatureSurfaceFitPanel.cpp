#include "ui/RobotFeatureSurfaceFitPanel.h"

#include "data/RobotDataManager.h"
#include "data/RobotDataObject.h"
#include "model/RobotPointCloudModel.h"

#include <cmath>

#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QSignalBlocker>
#include <QTreeWidget>
#include <QVBoxLayout>

namespace
{
constexpr int kRoleModelId = Qt::UserRole + 1;
constexpr int kRoleIsFeature = Qt::UserRole + 2;

bool parentIsPointCloud(RobotDataManager* manager, const QString& objectId)
{
    if (!manager || objectId.isEmpty())
    {
        return false;
    }
    const RobotDataObject object = manager->objectById(objectId);
    if (!object.isValid())
    {
        return false;
    }
    const RobotDataObject parent = manager->objectById(object.parentId);
    return parent.isValid() && parent.kind == RobotDataKind::PointCloud;
}

QTreeWidgetItem* findCloudItem(QTreeWidgetItem* item, const QString& modelId)
{
    if (!item || modelId.isEmpty())
    {
        return nullptr;
    }
    if (item->data(0, kRoleModelId).toString() == modelId)
    {
        return item;
    }
    for (int index = 0; index < item->childCount(); ++index)
    {
        if (QTreeWidgetItem* found = findCloudItem(item->child(index), modelId))
        {
            return found;
        }
    }
    return nullptr;
}
}

RobotFeatureSurfaceFitPanel::RobotFeatureSurfaceFitPanel(QWidget* parent)
    : QWidget(parent)
{
    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(8, 8, 8, 8);
    root->setSpacing(8);

    auto* title = new QLabel(tr("特征曲面拟合"), this);
    QFont titleFont = title->font();
    titleFont.setBold(true);
    title->setFont(titleFont);
    root->addWidget(title);

    auto* tip = new QLabel(
        tr("选择特征点云后会以蓝色标出。提取会在该特征下生成「名称-距离mm」点云。拟合时先连成三角网格，去掉飞点和大残差点，再得到弯曲的二次曲面。"),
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
    root->addWidget(cloudGroup);

    auto* paramGroup = new QGroupBox(tr("提取"), this);
    auto* form = new QFormLayout(paramGroup);
    distanceSpin_ = new QDoubleSpinBox(paramGroup);
    distanceSpin_->setRange(2.0, 200.0);
    distanceSpin_->setDecimals(1);
    distanceSpin_->setSingleStep(1.0);
    distanceSpin_->setValue(15.0);
    distanceSpin_->setSuffix(tr(" mm"));
    form->addRow(tr("距离"), distanceSpin_);
    root->addWidget(paramGroup);

    extractButton_ = new QPushButton(tr("提取"), this);
    extractButton_->setEnabled(false);
    root->addWidget(extractButton_);

    fitButton_ = new QPushButton(tr("拟合"), this);
    fitButton_->setEnabled(false);
    root->addWidget(fitButton_);

    auto* clearButton = new QPushButton(tr("清除"), this);
    root->addWidget(clearButton);

    resultLabel_ = new QLabel(tr("尚未提取"), this);
    resultLabel_->setWordWrap(true);
    root->addWidget(resultLabel_);

    statusLabel_ = new QLabel(tr("请选择特征点云"), this);
    statusLabel_->setWordWrap(true);
    root->addWidget(statusLabel_);
    root->addStretch();

    connect(refreshButton, &QPushButton::clicked, this, &RobotFeatureSurfaceFitPanel::onRefreshClicked);
    connect(extractButton_, &QPushButton::clicked, this, &RobotFeatureSurfaceFitPanel::onExtractClicked);
    connect(fitButton_, &QPushButton::clicked, this, &RobotFeatureSurfaceFitPanel::onFitClicked);
    connect(clearButton, &QPushButton::clicked, this, &RobotFeatureSurfaceFitPanel::onClearClicked);
    connect(
        cloudTree_,
        &QTreeWidget::currentItemChanged,
        this,
        [this](QTreeWidgetItem*, QTreeWidgetItem*) { onCloudTreeSelectionChanged(); });
    connect(
        distanceSpin_,
        QOverload<double>::of(&QDoubleSpinBox::valueChanged),
        this,
        &RobotFeatureSurfaceFitPanel::onDistanceChanged);
}

void RobotFeatureSurfaceFitPanel::setDataManager(RobotDataManager* manager)
{
    dataManager_ = manager;
    refreshPointCloudList();
}

void RobotFeatureSurfaceFitPanel::setResultText(const QString& text)
{
    if (resultLabel_)
    {
        resultLabel_->setText(text);
    }
}

void RobotFeatureSurfaceFitPanel::markExtractReady(
    bool ready,
    const QString& featureId,
    double distanceMm)
{
    extractReady_ = ready;
    if (ready)
    {
        if (!featureId.isEmpty())
        {
            extractedFeatureId_ = featureId;
            extractedDistance_ = distanceMm;
        }
        else
        {
            const Selection selection = currentSelection();
            extractedFeatureId_ = selection.modelId;
            extractedDistance_ = distanceSpin_ ? distanceSpin_->value() : 15.0;
        }
    }
    else
    {
        extractedFeatureId_.clear();
        extractedDistance_ = -1.0;
    }
    updateActionButtons();
}

void RobotFeatureSurfaceFitPanel::refreshPointCloudList()
{
    if (!cloudTree_)
    {
        return;
    }
    const QString previousId = currentSelection().modelId;
    const QSignalBlocker blocker(cloudTree_);
    cloudTree_->clear();
    if (!dataManager_)
    {
        setStatus(tr("数据管理器未就绪"));
        updateActionButtons();
        Q_EMIT selectionChanged(QString());
        return;
    }

    int rootCount = 0;
    const auto sceneModels = dataManager_->sceneModels();
    for (const auto& sceneModel : sceneModels)
    {
        auto* pointCloud = dynamic_cast<RobotPointCloudModel*>(sceneModel.get());
        if (!pointCloud || parentIsPointCloud(dataManager_, pointCloud->id()))
        {
            continue;
        }
        ++rootCount;

        auto* rootItem = new QTreeWidgetItem(cloudTree_);
        rootItem->setText(
            0,
            tr("%1（全部 %2 点）").arg(pointCloud->name()).arg(pointCloud->cloud().pointCount()));
        rootItem->setData(0, kRoleModelId, pointCloud->id());
        rootItem->setData(0, kRoleIsFeature, 0);

        const QList<RobotDataObject> children = dataManager_->childObjects(pointCloud->id());
        for (const RobotDataObject& child : children)
        {
            if (child.kind != RobotDataKind::PointCloud)
            {
                continue;
            }
            auto childModel = std::dynamic_pointer_cast<RobotPointCloudModel>(
                dataManager_->pointCloudModel(child.id));
            auto* childItem = new QTreeWidgetItem(rootItem);
            const int pointCount = childModel ? childModel->cloud().pointCount() : 0;
            childItem->setText(0, tr("%1（%2 点）").arg(child.name).arg(pointCount));
            childItem->setData(0, kRoleModelId, child.id);
            childItem->setData(0, kRoleIsFeature, 1);
        }
        rootItem->setExpanded(true);
    }

    if (rootCount == 0)
    {
        setStatus(tr("场景中无点云，请先运行 YOLO 或导入点云"));
    }
    else
    {
        setStatus(tr("已列出 %1 个点云，请选择特征点云").arg(rootCount));
    }

    if (!previousId.isEmpty())
    {
        for (int index = 0; index < cloudTree_->topLevelItemCount(); ++index)
        {
            if (QTreeWidgetItem* item = findCloudItem(cloudTree_->topLevelItem(index), previousId))
            {
                cloudTree_->setCurrentItem(item);
                break;
            }
        }
    }
    if (currentSelection().modelId != extractedFeatureId_)
    {
        invalidateExtract();
    }
    updateActionButtons();
    const Selection selection = currentSelection();
    Q_EMIT selectionChanged(selection.valid ? selection.modelId : QString());
}

void RobotFeatureSurfaceFitPanel::onRefreshClicked()
{
    refreshPointCloudList();
}

void RobotFeatureSurfaceFitPanel::onExtractClicked()
{
    const Selection selection = currentSelection();
    if (!selection.valid || !selection.feature)
    {
        setStatus(tr("请选择某个特征点云"));
        return;
    }
    const double distanceMm = distanceSpin_ ? distanceSpin_->value() : 15.0;
    Q_EMIT extractRequested(selection.modelId, distanceMm);
}

void RobotFeatureSurfaceFitPanel::onFitClicked()
{
    const Selection selection = currentSelection();
    const double distanceMm = distanceSpin_ ? distanceSpin_->value() : 15.0;
    if (!extractReady_ || !selection.feature || selection.modelId != extractedFeatureId_
        || std::abs(distanceMm - extractedDistance_) > 1e-3)
    {
        setStatus(tr("请先对当前特征点云提取本体点"));
        updateActionButtons();
        return;
    }
    Q_EMIT fitRequested(selection.modelId, distanceMm);
}

void RobotFeatureSurfaceFitPanel::onClearClicked()
{
    invalidateExtract();
    setResultText(tr("尚未提取"));
    Q_EMIT clearRequested();
}

void RobotFeatureSurfaceFitPanel::onCloudTreeSelectionChanged()
{
    const Selection selection = currentSelection();
    if (!extractReady_ || selection.modelId != extractedFeatureId_)
    {
        invalidateExtract();
    }
    if (!selection.valid)
    {
        setStatus(tr("请选择特征点云"));
    }
    else if (!selection.feature)
    {
        setStatus(tr("已选中整朵点云（蓝色）。拟合请选择其下的特征点云"));
    }
    else
    {
        setStatus(tr("已选中特征点云（蓝色），可提取周围本体点"));
    }
    updateActionButtons();
    Q_EMIT selectionChanged(selection.valid ? selection.modelId : QString());
}

void RobotFeatureSurfaceFitPanel::onDistanceChanged()
{
    invalidateExtract();
    updateActionButtons();
}

RobotFeatureSurfaceFitPanel::Selection RobotFeatureSurfaceFitPanel::currentSelection() const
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
    selection.feature = item->data(0, kRoleIsFeature).toInt() != 0;
    selection.valid = !selection.modelId.isEmpty();
    return selection;
}

void RobotFeatureSurfaceFitPanel::invalidateExtract()
{
    extractReady_ = false;
    extractedFeatureId_.clear();
    extractedDistance_ = -1.0;
}

void RobotFeatureSurfaceFitPanel::setOperationBusy(bool busy)
{
    operationBusy_ = busy;
    updateActionButtons();
}

void RobotFeatureSurfaceFitPanel::updateActionButtons()
{
    if (operationBusy_)
    {
        if (extractButton_)
        {
            extractButton_->setEnabled(false);
        }
        if (fitButton_)
        {
            fitButton_->setEnabled(false);
        }
        return;
    }
    const Selection selection = currentSelection();
    if (extractButton_)
    {
        extractButton_->setEnabled(selection.valid && selection.feature);
    }
    if (fitButton_)
    {
        const double distanceMm = distanceSpin_ ? distanceSpin_->value() : 15.0;
        const bool sameExtract = extractReady_ && selection.feature
            && selection.modelId == extractedFeatureId_
            && std::abs(distanceMm - extractedDistance_) <= 1e-3;
        fitButton_->setEnabled(sameExtract);
    }
}

void RobotFeatureSurfaceFitPanel::setStatus(const QString& text)
{
    if (statusLabel_)
    {
        statusLabel_->setText(text);
    }
}
