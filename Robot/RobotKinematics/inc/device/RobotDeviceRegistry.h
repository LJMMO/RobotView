#ifndef _ROBOTKINEMATICS_DEVICE_REGISTRY_H_
#define _ROBOTKINEMATICS_DEVICE_REGISTRY_H_
#include "RobotExport.h"

#include "device/RobotDevice.h"

#include <QHash>
#include <QtGlobal>

#include <memory>
#include <vector>

// 每个工作区（文档）持有一份，见 RobotDeviceLibraryModule。
// 机械臂等设备的唯一实体仓库：按 id 索引，revision 表达对象已变。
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

    /// 当前 revision；设备不存在时返回 0。
    quint64 revision(const QString& deviceId) const;
    /// 自增 revision 并返回新值；设备不存在时不创建条目。
    quint64 bumpRevision(const QString& deviceId);
    void clearRevision(const QString& deviceId);

private:
    QHash<QString, std::shared_ptr<RobotDevice>> devicesById_;
    QHash<QString, quint64> revisions_;
};

#endif // _ROBOTKINEMATICS_DEVICE_REGISTRY_H_
