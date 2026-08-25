#include "ui/RobotTpStrategyModule.h"

#include "ui/RobotTpStrategyPanel.h"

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

void RobotTpStrategyModule::stopFeatureSelection()
{
    if (panel_)
    {
        panel_->stopFeatureSelection();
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
