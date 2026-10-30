#include "ui/RobotPointCloudProcessingModule.h"

#include "ui/RobotPointCloudFilterPanel.h"
#include "ui/RobotPointCloudMatchPanel.h"
#include "ui/RobotPointCloudSegmentPanel.h"

#include "events/RobotDataEvents.h"
#include "data/RobotDataManager.h"
#include "model/RobotPointCloudModel.h"
#include "msg/RobotMessageTopics.h"
#include "msg/RobotPropertyPayload.h"

#include <QTabWidget>
#include <QVBoxLayout>

namespace
{
constexpr int kPointCloudProcessingDockMinimumWidth = 380;
}

RobotPointCloudProcessingModule::RobotPointCloudProcessingModule(QWidget* parent)
    : QWidget(parent)
{
    centralPlaceholder_ = new QWidget(this);
    auto* centralLayout = new QVBoxLayout(centralPlaceholder_);
    centralLayout->setContentsMargins(0, 0, 0, 0);

    dockRoot_ = new QWidget;
    auto* dockLayout = new QVBoxLayout(dockRoot_);
    dockLayout->setContentsMargins(0, 0, 0, 0);
    dockLayout->setSpacing(0);

    tabs_ = new QTabWidget(dockRoot_);
    matchPanel_ = new RobotPointCloudMatchPanel(tabs_);
    filterPanel_ = new RobotPointCloudFilterPanel(tabs_);
    segmentPanel_ = new RobotPointCloudSegmentPanel(tabs_);
    tabs_->addTab(matchPanel_, tr("匹配"));
    tabs_->addTab(filterPanel_, tr("滤波"));
    tabs_->addTab(segmentPanel_, tr("分割"));
    dockLayout->addWidget(tabs_);

    const auto forwardCloud = [this](const std::shared_ptr<RobotPointCloudModel>& model) {
        Q_EMIT processedCloudReady(model);
    };
    connect(matchPanel_, &RobotPointCloudMatchPanel::processedCloudReady, this, forwardCloud);
    connect(filterPanel_, &RobotPointCloudFilterPanel::processedCloudReady, this, forwardCloud);
    connect(segmentPanel_, &RobotPointCloudSegmentPanel::processedCloudReady, this, forwardCloud);
}

QString RobotPointCloudProcessingModule::moduleId() const
{
    return QStringLiteral("pointcloudprocessing");
}

QString RobotPointCloudProcessingModule::title() const
{
    return tr("点云处理");
}

QWidget* RobotPointCloudProcessingModule::centralWidget()
{
    return centralPlaceholder_;
}

QList<RobotWorkspaceModule::DockSpec> RobotPointCloudProcessingModule::docks() const
{
    DockSpec processing;
    processing.title = tr("点云处理");
    processing.widget = dockRoot_;
    processing.area = Qt::LeftDockWidgetArea;
    processing.preferredWidth = kPointCloudProcessingDockMinimumWidth;
    processing.tabGroup = QStringLiteral("viewerLeft");
    return {processing};
}

void RobotPointCloudProcessingModule::setDataManager(RobotDataManager* manager)
{
    dataManager_ = manager;
    if (matchPanel_)
    {
        matchPanel_->setDataManager(manager);
    }
    if (filterPanel_)
    {
        filterPanel_->setDataManager(manager);
    }
    if (segmentPanel_)
    {
        segmentPanel_->setDataManager(manager);
    }
}

void RobotPointCloudProcessingModule::setMessageBus(RobotMessageBus* bus)
{
    RobotWorkspaceModule::setMessageBus(bus);
    if (!messageBus())
    {
        return;
    }

    connect(this, &RobotPointCloudProcessingModule::processedCloudReady, this,
        [this](const std::shared_ptr<RobotPointCloudModel>& model) {
            if (!model || !dataManager_ || !messageBus())
            {
                return;
            }
            const QString modelId = dataManager_->registerPointCloudModel(
                model,
                QStringLiteral("__backend_scene__"),
                true);
            if (modelId.isEmpty())
            {
                return;
            }
            RobotDataPointCloudReadyEvent event;
            event.modelId = modelId;
            publishMessage(
                RobotMessageTopics::DataPointCloudReady(),
                RobotPropertyPayload::make(QStringLiteral("pointCloudReady"), event));
        });
}

void RobotPointCloudProcessingModule::activate()
{
    if (matchPanel_)
    {
        matchPanel_->refreshCloudList();
    }
    if (filterPanel_)
    {
        filterPanel_->refreshCloudList();
    }
    if (segmentPanel_)
    {
        segmentPanel_->refreshCloudList();
    }
}
