#include "ui/RobotTpStrategyModule.h"



#include "ui/RobotTpStrategyPanel.h"

#include "io/RobotJunProject.h"



#include "events/RobotCommandEvents.h"

#include "msg/RobotMessageBus.h"

#include "msg/RobotMessageTopics.h"

#include "msg/RobotPropertyPayload.h"



#include <QVBoxLayout>



namespace

{

constexpr int kTpStrategyDockMinimumWidth = 400;

}



RobotTpStrategyModule::RobotTpStrategyModule(QWidget* parent)

    : QWidget(parent)

{

    centralPlaceholder_ = new QWidget(this);

    auto* centralLayout = new QVBoxLayout(centralPlaceholder_);

    centralLayout->setContentsMargins(0, 0, 0, 0);



    dockRoot_ = new QWidget;

    auto* dockLayout = new QVBoxLayout(dockRoot_);

    dockLayout->setContentsMargins(0, 0, 0, 0);

    dockLayout->setSpacing(0);



    panel_ = new RobotTpStrategyPanel(dockRoot_);

    dockLayout->addWidget(panel_);



    connect(

        panel_,

        &RobotTpStrategyPanel::appendPolishingTrajectoryRequested,

        this,

        &RobotTpStrategyModule::appendPolishingTrajectoryRequested);

    connect(

        panel_,

        &RobotTpStrategyPanel::previewPathRequested,

        this,

        &RobotTpStrategyModule::previewPathRequested);

    connect(

        panel_,

        &RobotTpStrategyPanel::cadFeaturePickRequested,

        this,

        &RobotTpStrategyModule::cadFeaturePickRequested);

    connect(

        panel_,

        &RobotTpStrategyPanel::cadFeaturePickStopRequested,

        this,

        &RobotTpStrategyModule::cadFeaturePickStopRequested);

}



QString RobotTpStrategyModule::moduleId() const

{

    return QStringLiteral("trajectory_strategy");

}



QString RobotTpStrategyModule::title() const

{

    return tr("创建打磨轨迹");

}



QWidget* RobotTpStrategyModule::centralWidget()

{

    return centralPlaceholder_;

}



QList<RobotWorkspaceModule::DockSpec> RobotTpStrategyModule::docks() const

{

    DockSpec planning;

    planning.dockId = QStringLiteral("tpstrategy.polishing");

    planning.title = tr("创建打磨轨迹");

    planning.widget = dockRoot_;

    planning.area = Qt::LeftDockWidgetArea;

    planning.preferredWidth = kTpStrategyDockMinimumWidth;

    planning.tabGroup = QStringLiteral("viewerLeft");

    return {planning};

}



void RobotTpStrategyModule::setDataManager(RobotDataManager* manager)

{

    dataManager_ = manager;

    if (panel_)

    {

        panel_->setDataManager(manager);

    }

}



void RobotTpStrategyModule::setMessageBus(RobotMessageBus* bus)

{

    RobotWorkspaceModule::setMessageBus(bus);

    if (!messageBus())

    {

        return;

    }



    connect(

        this,

        &RobotTpStrategyModule::appendPolishingTrajectoryRequested,

        this,

        [this](

            const std::vector<Pose6d>& approachMm,

            const std::vector<Pose6d>& machiningMm,

            const std::vector<Pose6d>& retractMm) {

            RobotCommandTpAppendPolishingTrajectoryRequest request;

            request.approachMm = approachMm;

            request.machiningMm = machiningMm;

            request.retractMm = retractMm;

            publishMessage(

                RobotMessageTopics::CommandTpAppendPolishingTrajectoryRequest(),

                RobotPropertyPayload::make(QStringLiteral("tpAppendPolishing"), request));

        });

    connect(

        this,

        &RobotTpStrategyModule::previewPathRequested,

        this,

        [this](const std::vector<Pose6d>& posesMm, const RobotTpPreviewDisplayOptions& display) {

            RobotCommandTpPreviewPathRequest request;

            request.posesMm = posesMm;

            request.showAxisX = display.showAxisX;

            request.showAxisY = display.showAxisY;

            request.showAxisZ = display.showAxisZ;

            request.showPathLines = display.showPathLines;

            publishMessage(

                RobotMessageTopics::CommandTpPreviewPathRequest(),

                RobotPropertyPayload::make(QStringLiteral("tpPreviewPath"), request));

        });

    connect(

        this,

        &RobotTpStrategyModule::cadFeaturePickRequested,

        this,

        [this](int pickKind, bool continuous) {

            RobotCommandTpCadFeaturePickRequest request;

            request.pickKind = pickKind;

            request.continuous = continuous;

            publishMessage(

                RobotMessageTopics::CommandTpCadFeaturePickRequest(),

                RobotPropertyPayload::make(QStringLiteral("tpCadFeaturePick"), request));

        });

    connect(

        this,

        &RobotTpStrategyModule::cadFeaturePickStopRequested,

        this,

        [this]() {

            publishMessage(

                RobotMessageTopics::CommandTpCadFeaturePickStop(),

                RobotPropertyPayload::make(QStringLiteral("tpCadFeaturePickStop"), QString()));

        });



    messageBus()->subscribeTyped<RobotCommandTpCadFeaturePicked>(

        RobotMessageTopics::CommandTpCadFeaturePicked(),

        [this](const RobotCommandTpCadFeaturePicked& picked) {

            if (picked.edgeIndex >= 0)

            {

                onCadFeatureEdgePicked(picked.modelId, picked.edgeIndex);

            }

            else if (picked.faceIndex >= 0)

            {

                onCadFeatureFacePicked(picked.modelId, picked.faceIndex);

            }

        });

}



void RobotTpStrategyModule::setPlanningEnvironment(const RobotTpStrategyEnvironment& environment)

{

    if (panel_)

    {

        panel_->setPlanningEnvironment(environment);

    }

}



void RobotTpStrategyModule::setPlanningEnvironmentRefresh(std::function<void()> refresh)

{

    if (panel_)

    {

        panel_->setPlanningEnvironmentRefresh(std::move(refresh));

    }

}



void RobotTpStrategyModule::activate()

{

    if (panel_)

    {

        panel_->reloadProcessCatalog();

    }

}



void RobotTpStrategyModule::deactivate()

{

    stopFeatureSelection();

}



void RobotTpStrategyModule::onDockDeactivated(const QString& dockId)

{

    if (dockId == QStringLiteral("tpstrategy.polishing"))

    {

        stopFeatureSelection();

    }

}



void RobotTpStrategyModule::stopFeatureSelection()

{

    if (panel_)

    {

        panel_->stopFeatureSelection();

    }

}

bool RobotTpStrategyModule::saveToProject(RobotJunProjectWriter& writer, QString& errorMessage)
{
    errorMessage.clear();
    if (!panel_)
    {
        return true;
    }
    if (!writer.putJson(RobotJun::trajectoryEntry(), panel_->exportProjectState()))
    {
        errorMessage = writer.errorString();
        return false;
    }
    writer.markSection(RobotJun::trajectorySection());
    return true;
}

bool RobotTpStrategyModule::loadFromProject(RobotJunProjectReader& reader, QString& errorMessage)
{
    errorMessage.clear();
    if (!reader.hasSection(RobotJun::trajectorySection()) || !panel_)
    {
        return true;
    }
    bool ok = false;
    const QJsonObject state = reader.jsonObject(RobotJun::trajectoryEntry(), &ok);
    if (!ok)
    {
        errorMessage = tr("工程包缺少轨迹工艺：%1").arg(RobotJun::trajectoryEntry());
        return false;
    }
    panel_->importProjectState(state);
    return true;
}

void RobotTpStrategyModule::resetProjectData()
{
    if (panel_)
    {
        panel_->clearProjectState();
    }
}



void RobotTpStrategyModule::onCadFeatureEdgePicked(const QString& modelId, int edgeIndex)

{

    if (panel_)

    {

        panel_->applyCadFeaturePickResult(modelId, 1, edgeIndex);

    }

}



void RobotTpStrategyModule::onCadFeatureFacePicked(const QString& modelId, int faceIndex)

{

    if (panel_)

    {

        panel_->applyCadFeaturePickResult(modelId, 2, faceIndex);

    }

}

