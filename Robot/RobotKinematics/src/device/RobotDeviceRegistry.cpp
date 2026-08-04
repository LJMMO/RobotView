#include "device/RobotDeviceRegistry.h"

#include "device/RobotArmDevice.h"

void RobotDeviceRegistry::clear()
{
    devices_.clear();
}

void RobotDeviceRegistry::addDevice(const std::shared_ptr<RobotDevice>& device)
{
    if (!device || device->id().isEmpty())
    {
        return;
    }
    for (auto& existing : devices_)
    {
        if (existing && existing->id() == device->id())
        {
            existing = device;
            return;
        }
    }
    devices_.push_back(device);
}

bool RobotDeviceRegistry::removeDevice(const QString& deviceId)
{
    for (auto iterator = devices_.begin(); iterator != devices_.end(); ++iterator)
    {
        if (*iterator && (*iterator)->id() == deviceId)
        {
            devices_.erase(iterator);
            return true;
        }
    }
    return false;
}

std::shared_ptr<RobotDevice> RobotDeviceRegistry::device(const QString& deviceId) const
{
    for (const auto& existing : devices_)
    {
        if (existing && existing->id() == deviceId)
        {
            return existing;
        }
    }
    return nullptr;
}

std::vector<std::shared_ptr<RobotDevice>> RobotDeviceRegistry::devices() const
{
    return devices_;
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
