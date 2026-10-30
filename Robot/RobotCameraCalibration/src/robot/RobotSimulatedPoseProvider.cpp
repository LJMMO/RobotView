#include "robot/RobotSimulatedPoseProvider.h"

#include <QtMath>

QString RobotSimulatedPoseProvider::name() const
{
    return QStringLiteral("模拟机器人");
}

bool RobotSimulatedPoseProvider::isConnected() const
{
    return true;
}

bool RobotSimulatedPoseProvider::readPose(Pose6d& pose, QString& message)
{
    const double angle = index_ * 12.0;
    pose.x = 350.0 + 40.0 * std::cos(qDegreesToRadians(angle));
    pose.y = 120.0 + 40.0 * std::sin(qDegreesToRadians(angle));
    pose.z = 280.0 + index_ * 2.0;
    pose.rx = 175.0 + index_ * 0.5;
    pose.ry = 5.0 + index_ * 1.2;
    pose.rz = -90.0 + index_ * 2.0;
    ++index_;
    message = QStringLiteral("已读取模拟位姿 #%1").arg(index_);
    return true;
}
