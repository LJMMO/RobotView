#ifndef _ROBOTKINEMATICS_URDF_JOINT_H_
#define _ROBOTKINEMATICS_URDF_JOINT_H_
#include "RobotExport.h"

#include "core/RobotTransform3d.h"

#include <QString>
#include <array>

// URDF 标准关节描述：parent → child 的 origin 变换 + 关节轴 + 限位。
// 内存单位：长度 mm，角度 rad。URDF 文件为 SI 米，导入时已换算。
enum class RobotUrdfJointType
{
    Fixed = 0,
    Revolute,
    Continuous,
    Prismatic
};

struct ROBOTKINEMATICS_API RobotUrdfJoint
{
    QString name;
    QString parentLink;
    QString childLink;
    RobotUrdfJointType type = RobotUrdfJointType::Revolute;
    RobotTransform3d origin = RobotTransform3d::identity();
    std::array<double, 3> axis = {0.0, 0.0, 1.0};
    double minLimit = -3.141592653589793;
    double maxLimit = 3.141592653589793;
    double velocityLimit = 1.0;

    bool isActuated() const
    {
        return type == RobotUrdfJointType::Revolute ||
               type == RobotUrdfJointType::Continuous ||
               type == RobotUrdfJointType::Prismatic;
    }
};

#endif // _ROBOTKINEMATICS_URDF_JOINT_H_
