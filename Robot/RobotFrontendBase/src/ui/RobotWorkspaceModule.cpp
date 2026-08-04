#include "ui/RobotWorkspaceModule.h"

RobotWorkspaceModule::RobotWorkspaceModule() = default;

RobotWorkspaceModule::~RobotWorkspaceModule() = default;

void RobotWorkspaceModule::setDataManager(RobotDataManager* /*manager*/)
{
}

void RobotWorkspaceModule::activate()
{
}

void RobotWorkspaceModule::deactivate()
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
