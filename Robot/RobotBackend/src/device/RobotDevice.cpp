#include "device/RobotDevice.h"

QString robotDeviceTypeLabel(RobotDeviceType type)
{
    switch (type)
    {
    case RobotDeviceType::Arm:
        return QStringLiteral("机械臂");
    case RobotDeviceType::Unknown:
    default:
        return QStringLiteral("未知设备");
    }
}
