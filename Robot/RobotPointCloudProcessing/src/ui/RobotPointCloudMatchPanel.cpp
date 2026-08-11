#include "ui/RobotPointCloudMatchPanel.h"

#include "ui/RobotPointCloudComboBox.h"
#include "core/RobotTypes.h"
#include "data/RobotDataManager.h"
#include "model/RobotPointCloudModel.h"
#include "model/RobotSceneModel.h"

#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QLabel>
#include <QPushButton>
#include <QSpinBox>
#include <QUuid>
#include <QVBoxLayout>

#include <QtConcurrent/QtConcurrentRun>
#include <QFutureWatcher>

RobotPointCloudMatchPanel::RobotPointCloudMatchPanel(QWidget* parent)
    : QWidget(parent)
{
    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(8, 8, 8, 8);
    root->setSpacing(8);

    auto* title = new QLabel(tr("点云匹配"), this);
    QFont titleFont = title->font();
    titleFont.setBold(true);
    title->setFont(titleFont);
    root->addWidget(title);

    auto* tip = new QLabel(
        tr("使用 ICP 将「源点云」对齐到「目标点云」。匹配成功后会在场景中生成对齐后的新点云。"
           "点击下拉框时会自动刷新点云列表。"),
        this);
    tip->setWordWrap(true);
    tip->setStyleSheet(QStringLiteral("color: #666;"));
    root->addWidget(tip);

    auto* cloudGroup = new QGroupBox(tr("点云选择"), this);
    auto* cloudForm = new QFormLayout(cloudGroup);
    sourceCombo_ = new RobotPointCloudComboBox(cloudGroup);
    targetCombo_ = new RobotPointCloudComboBox(cloudGroup);
    sourceCombo_->setAboutToPopupHandler([this]() { refreshCloudList(); });
    targetCombo_->setAboutToPopupHandler([this]() { refreshCloudList(); });
    cloudForm->addRow(tr("源点云"), sourceCombo_);
    cloudForm->addRow(tr("目标点云"), targetCombo_);
    root->addWidget(cloudGroup);

    auto* paramGroup = new QGroupBox(tr("ICP 参数"), this);
    auto* paramForm = new QFormLayout(paramGroup);
    maxCorrSpin_ = new QDoubleSpinBox(paramGroup);
    maxCorrSpin_->setRange(0.001, 1.0);
    maxCorrSpin_->setDecimals(3);
    maxCorrSpin_->setSingleStep(0.005);
    maxCorrSpin_->setValue(0.050);
    maxCorrSpin_->setSuffix(tr(" m"));
    paramForm->addRow(tr("最大对应距离"), maxCorrSpin_);

    maxIterSpin_ = new QSpinBox(paramGroup);
    maxIterSpin_->setRange(1, 500);
    maxIterSpin_->setValue(50);
    paramForm->addRow(tr("最大迭代次数"), maxIterSpin_);

    voxelSpin_ = new QDoubleSpinBox(paramGroup);
    voxelSpin_->setRange(0.0, 0.100);
    voxelSpin_->setDecimals(3);
    voxelSpin_->setSingleStep(0.001);
    voxelSpin_->setValue(0.005);
    voxelSpin_->setSuffix(tr(" m"));
    voxelSpin_->setSpecialValueText(tr("不下采样"));
    paramForm->addRow(tr("体素边长"), voxelSpin_);
    root->addWidget(paramGroup);

    matchButton_ = new QPushButton(tr("开始匹配"), this);
    root->addWidget(matchButton_);

    resultLabel_ = new QLabel(tr("尚未匹配"), this);
    resultLabel_->setWordWrap(true);
    root->addWidget(resultLabel_);

    statusLabel_ = new QLabel(tr("请选择源点云与目标点云"), this);
    statusLabel_->setWordWrap(true);
    root->addWidget(statusLabel_);
    root->addStretch();

    connect(matchButton_, &QPushButton::clicked, this, &RobotPointCloudMatchPanel::onMatchClicked);
}

void RobotPointCloudMatchPanel::setDataManager(RobotDataManager* manager)
{
    dataManager_ = manager;
    refreshCloudList();
}

void RobotPointCloudMatchPanel::refreshCloudList()
{
    const QString sourceId = selectedCloudId(sourceCombo_);
    const QString targetId = selectedCloudId(targetCombo_);
    sourceCombo_->clear();
    targetCombo_->clear();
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
        const QString text = QStringLiteral("%1 (%2 点)")
            .arg(cloudModel->name())
            .arg(cloudModel->cloud().pointCount());
        sourceCombo_->addItem(text, cloudModel->id());
        targetCombo_->addItem(text, cloudModel->id());
    }

    const auto restore = [](QComboBox* combo, const QString& id) {
        if (!combo || id.isEmpty())
        {
            return;
        }
        const int index = combo->findData(id);
        if (index >= 0)
        {
            combo->setCurrentIndex(index);
        }
    };
    restore(sourceCombo_, sourceId);
    restore(targetCombo_, targetId);
}

void RobotPointCloudMatchPanel::setBusy(bool busy)
{
    busy_ = busy;
    if (matchButton_)
    {
        matchButton_->setEnabled(!busy);
    }
    if (sourceCombo_)
    {
        sourceCombo_->setEnabled(!busy);
    }
    if (targetCombo_)
    {
        targetCombo_->setEnabled(!busy);
    }
    if (maxCorrSpin_)
    {
        maxCorrSpin_->setEnabled(!busy);
    }
    if (maxIterSpin_)
    {
        maxIterSpin_->setEnabled(!busy);
    }
    if (voxelSpin_)
    {
        voxelSpin_->setEnabled(!busy);
    }
}

QString RobotPointCloudMatchPanel::selectedCloudId(const QComboBox* combo) const
{
    if (!combo || combo->currentIndex() < 0)
    {
        return {};
    }
    return combo->currentData().toString();
}

void RobotPointCloudMatchPanel::onMatchClicked()
{
    if (busy_ || !dataManager_)
    {
        return;
    }

    const QString sourceId = selectedCloudId(sourceCombo_);
    const QString targetId = selectedCloudId(targetCombo_);
    if (sourceId.isEmpty() || targetId.isEmpty())
    {
        statusLabel_->setText(tr("请选择源点云与目标点云"));
        return;
    }
    if (sourceId == targetId)
    {
        statusLabel_->setText(tr("源点云与目标点云不能相同"));
        return;
    }

    const auto sourceModel = std::dynamic_pointer_cast<RobotPointCloudModel>(
        dataManager_->pointCloudModel(sourceId));
    const auto targetModel = std::dynamic_pointer_cast<RobotPointCloudModel>(
        dataManager_->pointCloudModel(targetId));
    if (!sourceModel || !targetModel)
    {
        statusLabel_->setText(tr("无法读取所选点云"));
        return;
    }

    RobotPointCloudIcpParams params;
    params.maxCorrespondenceDistance = maxCorrSpin_->value();
    params.maxIterations = maxIterSpin_->value();
    params.voxelLeafSize = voxelSpin_->value();

    const RobotColoredPointCloud sourceCloud = sourceModel->cloud();
    const RobotColoredPointCloud targetCloud = targetModel->cloud();
    const QString sourceName = sourceModel->name();
    const QString targetName = targetModel->name();

    setBusy(true);
    statusLabel_->setText(tr("ICP 匹配中…"));
    Q_EMIT statusMessage(tr("ICP 匹配中：%1 → %2").arg(sourceName, targetName));

    auto* watcher = new QFutureWatcher<RobotPointCloudIcpResult>(this);
    connect(watcher, &QFutureWatcher<RobotPointCloudIcpResult>::finished, this, [this, watcher, sourceName, targetName]() {
        RobotPointCloudIcpResult result;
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
            result.message = tr("ICP 匹配发生未知异常");
        }
        watcher->deleteLater();
        setBusy(false);

        if (!result.success)
        {
            statusLabel_->setText(result.message.isEmpty() ? tr("匹配失败") : result.message);
            resultLabel_->setText(tr("匹配失败"));
            Q_EMIT statusMessage(statusLabel_->text());
            return;
        }

        const Pose6d pose = result.transform.toPose();
        resultLabel_->setText(
            tr("fitness=%1\n位姿 xyz(m)=(%2, %3, %4)\nrxyz(deg)=(%5, %6, %7)")
                .arg(result.fitnessScore, 0, 'g', 6)
                .arg(pose.x, 0, 'f', 4)
                .arg(pose.y, 0, 'f', 4)
                .arg(pose.z, 0, 'f', 4)
                .arg(pose.rx, 0, 'f', 2)
                .arg(pose.ry, 0, 'f', 2)
                .arg(pose.rz, 0, 'f', 2));

        const QString objectId = QUuid::createUuid().toString(QUuid::WithoutBraces);
        const QString displayName = tr("%1→%2 对齐").arg(sourceName, targetName);
        const auto model = robotCreatePointCloudModel(
            objectId,
            displayName,
            QString(),
            result.alignedCloud);
        if (!model)
        {
            statusLabel_->setText(tr("匹配成功，但无法创建结果点云"));
            Q_EMIT statusMessage(statusLabel_->text());
            return;
        }

        statusLabel_->setText(result.message);
        Q_EMIT statusMessage(result.message);
        Q_EMIT processedCloudReady(model);
    });

    watcher->setFuture(QtConcurrent::run([sourceCloud, targetCloud, params]() {
        return RobotPointCloudIcpMatcher::match(sourceCloud, targetCloud, params);
    }));
}
