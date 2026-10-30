#include "ui/RobotPointCloudFilterPanel.h"

#include "ui/RobotPointCloudComboBox.h"
#include "data/RobotDataManager.h"
#include "filter/RobotPointCloudFilter.h"
#include "model/RobotPointCloudModel.h"
#include "model/RobotSceneModel.h"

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

RobotPointCloudFilterPanel::RobotPointCloudFilterPanel(QWidget* parent)
    : QWidget(parent)
{
    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(8, 8, 8, 8);
    root->setSpacing(8);

    auto* tip = new QLabel(
        tr("对选中点云执行体素下采样、统计离群点去除或轴向直通滤波，结果生成新点云。"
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

    auto* kindGroup = new QGroupBox(tr("滤波类型"), this);
    auto* kindForm = new QFormLayout(kindGroup);
    kindCombo_ = new QComboBox(kindGroup);
    kindCombo_->addItem(tr("体素下采样 (VoxelGrid)"), static_cast<int>(RobotPointCloudFilterKind::VoxelGrid));
    kindCombo_->addItem(tr("统计离群点 (SOR)"), static_cast<int>(RobotPointCloudFilterKind::StatisticalOutlier));
    kindCombo_->addItem(tr("直通滤波 X"), static_cast<int>(RobotPointCloudFilterKind::PassThroughX));
    kindCombo_->addItem(tr("直通滤波 Y"), static_cast<int>(RobotPointCloudFilterKind::PassThroughY));
    kindCombo_->addItem(tr("直通滤波 Z"), static_cast<int>(RobotPointCloudFilterKind::PassThroughZ));
    kindForm->addRow(tr("类型"), kindCombo_);
    root->addWidget(kindGroup);

    paramStack_ = new QStackedWidget(this);

    auto* voxelPage = new QWidget(paramStack_);
    auto* voxelForm = new QFormLayout(voxelPage);
    voxelSpin_ = new QDoubleSpinBox(voxelPage);
    voxelSpin_->setRange(1.0, 200.0);
    voxelSpin_->setDecimals(1);
    voxelSpin_->setSingleStep(1.0);
    voxelSpin_->setValue(5.0);
    voxelSpin_->setSuffix(tr(" mm"));
    voxelForm->addRow(tr("体素边长"), voxelSpin_);
    paramStack_->addWidget(voxelPage);

    auto* sorPage = new QWidget(paramStack_);
    auto* sorForm = new QFormLayout(sorPage);
    meanKSpin_ = new QSpinBox(sorPage);
    meanKSpin_->setRange(2, 500);
    meanKSpin_->setValue(50);
    sorForm->addRow(tr("邻域点数 meanK"), meanKSpin_);
    stddevSpin_ = new QDoubleSpinBox(sorPage);
    stddevSpin_->setRange(0.1, 10.0);
    stddevSpin_->setDecimals(2);
    stddevSpin_->setSingleStep(0.1);
    stddevSpin_->setValue(1.0);
    sorForm->addRow(tr("标准差倍数"), stddevSpin_);
    paramStack_->addWidget(sorPage);

    auto* passPage = new QWidget(paramStack_);
    auto* passForm = new QFormLayout(passPage);
    passMinSpin_ = new QDoubleSpinBox(passPage);
    passMinSpin_->setRange(-100000.0, 100000.0);
    passMinSpin_->setDecimals(1);
    passMinSpin_->setValue(-1000.0);
    passMinSpin_->setSuffix(tr(" mm"));
    passForm->addRow(tr("下限"), passMinSpin_);
    passMaxSpin_ = new QDoubleSpinBox(passPage);
    passMaxSpin_->setRange(-100000.0, 100000.0);
    passMaxSpin_->setDecimals(1);
    passMaxSpin_->setValue(1000.0);
    passMaxSpin_->setSuffix(tr(" mm"));
    passForm->addRow(tr("上限"), passMaxSpin_);
    passNegativeCheck_ = new QCheckBox(tr("取反（保留区间外）"), passPage);
    passForm->addRow(QString(), passNegativeCheck_);
    paramStack_->addWidget(passPage);

    root->addWidget(paramStack_);

    runButton_ = new QPushButton(tr("执行滤波"), this);
    root->addWidget(runButton_);
    statusLabel_ = new QLabel(tr("请选择点云与滤波类型"), this);
    statusLabel_->setWordWrap(true);
    root->addWidget(statusLabel_);
    root->addStretch();

    connect(runButton_, &QPushButton::clicked, this, &RobotPointCloudFilterPanel::onFilterClicked);
    connect(kindCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &RobotPointCloudFilterPanel::onKindChanged);
    onKindChanged(0);
}

void RobotPointCloudFilterPanel::setDataManager(RobotDataManager* manager)
{
    dataManager_ = manager;
    refreshCloudList();
}

void RobotPointCloudFilterPanel::refreshCloudList()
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

void RobotPointCloudFilterPanel::onKindChanged(int /*index*/)
{
    if (!kindCombo_ || !paramStack_)
    {
        return;
    }
    const auto kind = static_cast<RobotPointCloudFilterKind>(kindCombo_->currentData().toInt());
    if (kind == RobotPointCloudFilterKind::VoxelGrid)
    {
        paramStack_->setCurrentIndex(0);
    }
    else if (kind == RobotPointCloudFilterKind::StatisticalOutlier)
    {
        paramStack_->setCurrentIndex(1);
    }
    else
    {
        paramStack_->setCurrentIndex(2);
    }
}

void RobotPointCloudFilterPanel::setBusy(bool busy)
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

QString RobotPointCloudFilterPanel::selectedCloudId() const
{
    if (!cloudCombo_ || cloudCombo_->currentIndex() < 0)
    {
        return {};
    }
    return cloudCombo_->currentData().toString();
}

void RobotPointCloudFilterPanel::onFilterClicked()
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

    RobotPointCloudFilterParams params;
    params.kind = static_cast<RobotPointCloudFilterKind>(kindCombo_->currentData().toInt());
    params.voxelLeafSize = voxelSpin_->value();
    params.meanK = meanKSpin_->value();
    params.stddevMulThresh = stddevSpin_->value();
    params.passMin = passMinSpin_->value();
    params.passMax = passMaxSpin_->value();
    params.passNegative = passNegativeCheck_->isChecked();

    const RobotColoredPointCloud input = cloudModel->cloud();
    const QString sourceName = cloudModel->name();
    const QString kindName = kindCombo_->currentText();

    setBusy(true);
    statusLabel_->setText(tr("滤波中…"));
    Q_EMIT statusMessage(tr("点云滤波中：%1").arg(sourceName));

    auto* watcher = new QFutureWatcher<RobotPointCloudFilterResult>(this);
    connect(watcher, &QFutureWatcher<RobotPointCloudFilterResult>::finished, this, [this, watcher, sourceName, kindName]() {
        RobotPointCloudFilterResult result;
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
            result.message = tr("滤波发生未知异常");
        }
        watcher->deleteLater();
        setBusy(false);

        if (!result.success)
        {
            statusLabel_->setText(result.message.isEmpty() ? tr("滤波失败") : result.message);
            Q_EMIT statusMessage(statusLabel_->text());
            return;
        }

        const QString objectId = QUuid::createUuid().toString(QUuid::WithoutBraces);
        const QString displayName = tr("%1 [%2]").arg(sourceName, kindName);
        const auto model = robotCreatePointCloudModel(objectId, displayName, QString(), result.cloud);
        if (!model)
        {
            statusLabel_->setText(tr("滤波成功，但无法创建结果点云"));
            Q_EMIT statusMessage(statusLabel_->text());
            return;
        }
        statusLabel_->setText(result.message);
        Q_EMIT statusMessage(result.message);
        Q_EMIT processedCloudReady(model);
        refreshCloudList();
    });

    watcher->setFuture(QtConcurrent::run([input, params]() {
        return RobotPointCloudFilter::apply(input, params);
    }));
}
