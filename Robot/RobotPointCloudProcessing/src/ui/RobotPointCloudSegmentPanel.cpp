#include "ui/RobotPointCloudSegmentPanel.h"

#include "ui/RobotPointCloudComboBox.h"
#include "data/RobotDataManager.h"
#include "model/RobotPointCloudModel.h"
#include "model/RobotSceneModel.h"
#include "segmentation/RobotPointCloudSegmenter.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QLabel>
#include <QPushButton>
#include <QSpinBox>
#include <QStackedWidget>
#include <QUuid>
#include <QVBoxLayout>

#include <QtConcurrent/QtConcurrentRun>
#include <QFutureWatcher>

#include <initializer_list>

RobotPointCloudSegmentPanel::RobotPointCloudSegmentPanel(QWidget* parent)
    : QWidget(parent)
{
    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(8, 8, 8, 8);
    root->setSpacing(8);

    auto* tip = new QLabel(
        tr("平面分割（RANSAC）或欧式聚类。平面可输出内点/外点；聚类按点数降序输出多个簇。"
           "点击点云下拉框时会自动刷新列表。"),
        this);
    tip->setWordWrap(true);
    tip->setStyleSheet(QStringLiteral("color: #666;"));
    root->addWidget(tip);

    auto* cloudGroup = new QGroupBox(tr("输入点云"), this);
    auto* cloudForm = new QFormLayout(cloudGroup);
    cloudCombo_ = new RobotPointCloudComboBox(cloudGroup);
    cloudCombo_->setAboutToPopupHandler([this]() { refreshCloudList(); });
    cloudForm->addRow(tr("点云"), cloudCombo_);
    root->addWidget(cloudGroup);

    auto* kindGroup = new QGroupBox(tr("分割类型"), this);
    auto* kindForm = new QFormLayout(kindGroup);
    kindCombo_ = new QComboBox(kindGroup);
    kindCombo_->addItem(tr("平面分割 (RANSAC)"), static_cast<int>(RobotPointCloudSegmentKind::Plane));
    kindCombo_->addItem(tr("欧式聚类"), static_cast<int>(RobotPointCloudSegmentKind::EuclideanCluster));
    kindForm->addRow(tr("类型"), kindCombo_);
    root->addWidget(kindGroup);

    paramStack_ = new QStackedWidget(this);

    auto* planePage = new QWidget(paramStack_);
    auto* planeForm = new QFormLayout(planePage);
    planeDistSpin_ = new QDoubleSpinBox(planePage);
    planeDistSpin_->setRange(0.001, 0.500);
    planeDistSpin_->setDecimals(3);
    planeDistSpin_->setSingleStep(0.001);
    planeDistSpin_->setValue(0.010);
    planeDistSpin_->setSuffix(tr(" m"));
    planeForm->addRow(tr("距离阈值"), planeDistSpin_);
    planeIterSpin_ = new QSpinBox(planePage);
    planeIterSpin_->setRange(50, 10000);
    planeIterSpin_->setValue(1000);
    planeForm->addRow(tr("最大迭代"), planeIterSpin_);
    keepInliersCheck_ = new QCheckBox(tr("保留平面内点（否则保留外点）"), planePage);
    keepInliersCheck_->setChecked(true);
    planeForm->addRow(QString(), keepInliersCheck_);
    paramStack_->addWidget(planePage);

    auto* clusterPage = new QWidget(paramStack_);
    auto* clusterForm = new QFormLayout(clusterPage);
    clusterTolSpin_ = new QDoubleSpinBox(clusterPage);
    clusterTolSpin_->setRange(0.001, 0.500);
    clusterTolSpin_->setDecimals(3);
    clusterTolSpin_->setSingleStep(0.001);
    clusterTolSpin_->setValue(0.020);
    clusterTolSpin_->setSuffix(tr(" m"));
    clusterForm->addRow(tr("聚类容差"), clusterTolSpin_);
    clusterMinSpin_ = new QSpinBox(clusterPage);
    clusterMinSpin_->setRange(1, 1000000);
    clusterMinSpin_->setValue(50);
    clusterForm->addRow(tr("最小点数"), clusterMinSpin_);
    clusterMaxSpin_ = new QSpinBox(clusterPage);
    clusterMaxSpin_->setRange(1, 5000000);
    clusterMaxSpin_->setValue(250000);
    clusterForm->addRow(tr("最大点数"), clusterMaxSpin_);
    maxClustersSpin_ = new QSpinBox(clusterPage);
    maxClustersSpin_->setRange(1, 50);
    maxClustersSpin_->setValue(5);
    clusterForm->addRow(tr("最多输出簇数"), maxClustersSpin_);
    paramStack_->addWidget(clusterPage);

    root->addWidget(paramStack_);

    runButton_ = new QPushButton(tr("执行分割"), this);
    root->addWidget(runButton_);
    statusLabel_ = new QLabel(tr("请选择点云与分割类型"), this);
    statusLabel_->setWordWrap(true);
    root->addWidget(statusLabel_);
    root->addStretch();

    connect(runButton_, &QPushButton::clicked, this, &RobotPointCloudSegmentPanel::onSegmentClicked);
    connect(kindCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &RobotPointCloudSegmentPanel::onKindChanged);
    onKindChanged(0);
}

void RobotPointCloudSegmentPanel::setDataManager(RobotDataManager* manager)
{
    dataManager_ = manager;
    refreshCloudList();
}

void RobotPointCloudSegmentPanel::refreshCloudList()
{
    const QString currentId = selectedCloudId();
    cloudCombo_->clear();
    if (!dataManager_)
    {
        return;
    }
    for (const auto& sceneModel : dataManager_->sceneModels())
    {
        if (!sceneModel || sceneModel->kind() != RobotSceneModelKind::PointCloud)
        {
            continue;
        }
        const auto cloudModel = std::dynamic_pointer_cast<RobotPointCloudModel>(sceneModel);
        if (!cloudModel || cloudModel->cloud().empty())
        {
            continue;
        }
        cloudCombo_->addItem(
            QStringLiteral("%1 (%2 点)").arg(cloudModel->name()).arg(cloudModel->cloud().pointCount()),
            cloudModel->id());
    }
    const int index = cloudCombo_->findData(currentId);
    if (index >= 0)
    {
        cloudCombo_->setCurrentIndex(index);
    }
}

void RobotPointCloudSegmentPanel::onKindChanged(int /*index*/)
{
    if (!kindCombo_ || !paramStack_)
    {
        return;
    }
    paramStack_->setCurrentIndex(kindCombo_->currentIndex() == 0 ? 0 : 1);
}

void RobotPointCloudSegmentPanel::setBusy(bool busy)
{
    busy_ = busy;
    for (QWidget* widget : std::initializer_list<QWidget*>{
             cloudCombo_, kindCombo_, paramStack_, runButton_})
    {
        if (widget)
        {
            widget->setEnabled(!busy);
        }
    }
}

QString RobotPointCloudSegmentPanel::selectedCloudId() const
{
    if (!cloudCombo_ || cloudCombo_->currentIndex() < 0)
    {
        return {};
    }
    return cloudCombo_->currentData().toString();
}

void RobotPointCloudSegmentPanel::onSegmentClicked()
{
    if (busy_ || !dataManager_)
    {
        return;
    }
    const QString cloudId = selectedCloudId();
    if (cloudId.isEmpty())
    {
        statusLabel_->setText(tr("请选择输入点云"));
        return;
    }
    const auto cloudModel = std::dynamic_pointer_cast<RobotPointCloudModel>(
        dataManager_->pointCloudModel(cloudId));
    if (!cloudModel)
    {
        statusLabel_->setText(tr("无法读取所选点云"));
        return;
    }

    RobotPointCloudSegmentParams params;
    params.kind = static_cast<RobotPointCloudSegmentKind>(kindCombo_->currentData().toInt());
    params.planeDistanceThreshold = planeDistSpin_->value();
    params.planeMaxIterations = planeIterSpin_->value();
    params.keepPlaneInliers = keepInliersCheck_->isChecked();
    params.clusterTolerance = clusterTolSpin_->value();
    params.clusterMinSize = clusterMinSpin_->value();
    params.clusterMaxSize = clusterMaxSpin_->value();
    params.maxClustersToOutput = maxClustersSpin_->value();

    const RobotColoredPointCloud input = cloudModel->cloud();
    const QString sourceName = cloudModel->name();
    const QString kindName = kindCombo_->currentText();

    setBusy(true);
    statusLabel_->setText(tr("分割中…"));
    Q_EMIT statusMessage(tr("点云分割中：%1").arg(sourceName));

    auto* watcher = new QFutureWatcher<RobotPointCloudSegmentResult>(this);
    connect(watcher, &QFutureWatcher<RobotPointCloudSegmentResult>::finished, this, [this, watcher, sourceName, kindName]() {
        RobotPointCloudSegmentResult result;
        try
        {
            result = watcher->result();
        }
        catch (const std::exception& exception)
        {
            result.success = false;
            result.message = QString::fromUtf8(exception.what());
        }
        catch (...)
        {
            result.success = false;
            result.message = tr("分割发生未知异常");
        }
        watcher->deleteLater();
        setBusy(false);

        if (!result.success || result.clouds.empty())
        {
            statusLabel_->setText(result.message.isEmpty() ? tr("分割失败") : result.message);
            Q_EMIT statusMessage(statusLabel_->text());
            return;
        }

        int emitted = 0;
        for (int index = 0; index < static_cast<int>(result.clouds.size()); ++index)
        {
            const auto& cloud = result.clouds[static_cast<std::size_t>(index)];
            if (cloud.empty())
            {
                continue;
            }
            const QString objectId = QUuid::createUuid().toString(QUuid::WithoutBraces);
            const QString displayName = result.clouds.size() == 1
                ? tr("%1 [%2]").arg(sourceName, kindName)
                : tr("%1 [%2 #%3]").arg(sourceName, kindName).arg(index + 1);
            const auto model = robotCreatePointCloudModel(objectId, displayName, QString(), cloud);
            if (!model)
            {
                continue;
            }
            Q_EMIT processedCloudReady(model);
            ++emitted;
        }

        if (emitted <= 0)
        {
            statusLabel_->setText(tr("分割成功，但无法创建结果点云"));
        }
        else
        {
            statusLabel_->setText(result.message);
        }
        Q_EMIT statusMessage(statusLabel_->text());
        refreshCloudList();
    });

    watcher->setFuture(QtConcurrent::run([input, params]() {
        return RobotPointCloudSegmenter::apply(input, params);
    }));
}
