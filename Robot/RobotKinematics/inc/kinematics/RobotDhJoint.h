#ifndef _ROBOTKINEMATICS_JOINT_H_
#define _ROBOTKINEMATICS_JOINT_H_
#include "RobotExport.h"

#include <QString>

enum class RobotJointType
{
    Revolute = 0,
    Prismatic
};

// 标准 DH 参数（Modified DH 可后续扩展）。
struct ROBOTKINEMATICS_API RobotDhJoint
{
    QString name;
    RobotJointType type = RobotJointType::Revolute;
    double d = 0.0;
    double a = 0.0;
    double alpha = 0.0;
    double thetaOffset = 0.0;
    double minLimit = -3.141592653589793;
    double maxLimit = 3.141592653589793;
    double velocityLimit = 1.0;
    double lengthVisual = 0.08;
};

#endif // _ROBOTKINEMATICS_JOINT_H_
