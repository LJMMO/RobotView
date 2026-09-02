#include "ui/RobotWorkspaceModule.h"

#include "msg/RobotMessageBus.h"

RobotWorkspaceModule::RobotWorkspaceModule() = default;

RobotWorkspaceModule::~RobotWorkspaceModule() = default;

void RobotWorkspaceModule::setDataManager(RobotDataManager* /*manager*/)
{
}

void RobotWorkspaceModule::setMessageBus(RobotMessageBus* bus)
{
    messageBus_ = bus;
}

void RobotWorkspaceModule::publishMessage(const QString& topic, const RobotPropertyPayload& payload) const
{
    if (!messageBus_)
    {
        return;
    }
    messageBus_->publish(topic, moduleId(), payload);
}

void RobotWorkspaceModule::activate()
{
}

void RobotWorkspaceModule::deactivate()
{
}

void RobotWorkspaceModule::onDockActivated(const QString& /*dockId*/, bool /*active*/)
{
}

void RobotWorkspaceModule::onDockDeactivated(const QString& /*dockId*/)
{
}

void RobotWorkspaceModule::initializeModule()
{
}

void RobotWorkspaceModule::saveModuleSettings()
{
}

void RobotWorkspaceModule::applyThemeToModule()
{
}

void RobotWorkspaceModule::applyAppSettingsToModule()
{
}

bool RobotWorkspaceModule::saveToProject(RobotJunProjectWriter& /*writer*/, QString& /*errorMessage*/)
{
    return true;
}

bool RobotWorkspaceModule::loadFromProject(RobotJunProjectReader& /*reader*/, QString& /*errorMessage*/)
{
    return true;
}

void RobotWorkspaceModule::resetProjectData()
{
}

void RobotWorkspaceModule::setDirtyNotifier(DirtyNotifier notifier)
{
    dirtyNotifier_ = std::move(notifier);
}

void RobotWorkspaceModule::notifyDirty() const
{
    if (dirtyNotifier_)
    {
        dirtyNotifier_();
    }
}
