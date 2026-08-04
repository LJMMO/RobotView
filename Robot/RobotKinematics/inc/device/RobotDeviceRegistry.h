#ifndef _ROBOTKINEMATICS_DEVICE_REGISTRY_H_
#define _ROBOTKINEMATICS_DEVICE_REGISTRY_H_
#include "RobotExport.h"

#include "device/RobotDevice.h"

#include <memory>
#include <vector>

// 每个工作区（文档）持有一份，见 RobotDeviceLibraryModule。
class ROBOTKINEMATICS_API RobotDeviceRegistry
{
public:
    RobotDeviceRegistry() = default;

    RobotDeviceRegistry(const RobotDeviceRegistry&) = delete;
    RobotDeviceRegistry& operator=(const RobotDeviceRegistry&) = delete;

    void clear();
    void addDevice(const std::shared_ptr<RobotDevice>& device);
    bool removeDevice(const QString& deviceId);
    std::shared_ptr<RobotDevice> device(const QString& deviceId) const;
    std::vector<std::shared_ptr<RobotDevice>> devices() const;

    std::shared_ptr<class ROBOTKINEMATICS_API RobotArmDevice> armDevice(const QString& deviceId) const;

private:
    std::vector<std::shared_ptr<RobotDevice>> devices_;
};

#endif // _ROBOTKINEMATICS_DEVICE_REGISTRY_H_
