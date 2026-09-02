#include "device/RobotDeviceRegistry.h"

#include "device/RobotArmDevice.h"

#include <vector>

void RobotDeviceRegistry::clear()
{
    devicesById_.clear();
    revisions_.clear();
}

void RobotDeviceRegistry::addDevice(const std::shared_ptr<RobotDevice>& device)
{
    if (!device || device->id().isEmpty())
    {
        return;
    }
    const bool replaced = devicesById_.contains(device->id());
    devicesById_.insert(device->id(), device);
    if (!replaced)
    {
        revisions_.insert(device->id(), 0);
    }
    else
    {
        bumpRevision(device->id());
    }
}

bool RobotDeviceRegistry::removeDevice(const QString& deviceId)
{
    if (!devicesById_.remove(deviceId))
    {
        return false;
    }
    revisions_.remove(deviceId);
    return true;
}

std::shared_ptr<RobotDevice> RobotDeviceRegistry::device(const QString& deviceId) const
{
    return devicesById_.value(deviceId);
}

std::vector<std::shared_ptr<RobotDevice>> RobotDeviceRegistry::devices() const
{
    std::vector<std::shared_ptr<RobotDevice>> result;
    result.reserve(static_cast<size_t>(devicesById_.size()));
    for (auto iterator = devicesById_.constBegin(); iterator != devicesById_.constEnd(); ++iterator)
    {
        result.push_back(iterator.value());
    }
    return result;
}

std::shared_ptr<RobotArmDevice> RobotDeviceRegistry::armDevice(const QString& deviceId) const
{
    const auto found = device(deviceId);
    if (!found || found->deviceType() != RobotDeviceType::Arm)
    {
        return nullptr;
    }
    return std::dynamic_pointer_cast<RobotArmDevice>(found);
}

quint64 RobotDeviceRegistry::revision(const QString& deviceId) const
{
    return revisions_.value(deviceId, 0);
}

quint64 RobotDeviceRegistry::bumpRevision(const QString& deviceId)
{
    if (!devicesById_.contains(deviceId))
    {
        return 0;
    }
    quint64& revision = revisions_[deviceId];
    return ++revision;
}

void RobotDeviceRegistry::clearRevision(const QString& deviceId)
{
    revisions_.remove(deviceId);
}
