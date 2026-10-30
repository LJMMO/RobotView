#ifndef _ROBOTKINEMATICS_ARM_IMPORTER_H_
#define _ROBOTKINEMATICS_ARM_IMPORTER_H_
#include "RobotExport.h"

#include "device/RobotArmDevice.h"

#include <memory>

// 机械臂模型导入：优先使用 ROS 通用标准 URDF（SI 单位：m、rad）。
class ROBOTKINEMATICS_API RobotArmImporter
{
public:
    static bool importFromFile(
        const QString& filePath,
        std::shared_ptr<RobotArmDevice>& outArm,
        QString* errorMessage = nullptr);

    static bool importFromJsonFile(
        const QString& filePath,
        std::shared_ptr<RobotArmDevice>& outArm,
        QString* errorMessage = nullptr);

    static bool importFromUrdfFile(
        const QString& filePath,
        std::shared_ptr<RobotArmDevice>& outArm,
        QString* errorMessage = nullptr);
};

#endif // _ROBOTKINEMATICS_ARM_IMPORTER_H_