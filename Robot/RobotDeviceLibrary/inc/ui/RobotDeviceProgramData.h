#ifndef ROBOT_DEVICE_PROGRAM_DATA_H_
#define ROBOT_DEVICE_PROGRAM_DATA_H_

#include "RobotExport.h"
#include "simulation/RobotRobotProgram.h"

#include <QJsonArray>
#include <QString>

class ROBOTDEVICELIBRARY_API RobotDataManager;

namespace RobotDeviceProgramData
{
inline QString armObjectId(const QString& deviceId)
{
    return QStringLiteral("__backend_arm_%1__").arg(deviceId);
}

inline QString programObjectId(const QString& deviceId)
{
    return QStringLiteral("__backend_program_%1__").arg(deviceId);
}

/// 将程序与轨迹点挂到：机器人 → 程序 → 轨迹点。
void ROBOTDEVICELIBRARY_API syncProgramTree(
    RobotDataManager* manager,
    const QString& deviceId,
    const QString& armDisplayName,
    const RobotRobotProgram& program);

/// 从数据管理器读取机器人下的程序指令（用于仿真构建）。
bool ROBOTDEVICELIBRARY_API loadProgramFromDataManager(
    RobotDataManager* manager,
    const QString& deviceId,
    RobotRobotProgram& outProgram,
    QString* errorMessage = nullptr);

/// 指令列表与 JSON 互转，供数据管理器元数据与 .jun 工程包共用。
QJsonArray ROBOTDEVICELIBRARY_API programToJson(const RobotRobotProgram& program);
bool ROBOTDEVICELIBRARY_API programFromJson(
    const QJsonArray& array,
    RobotRobotProgram& outProgram,
    QString* errorMessage = nullptr);
}

#endif // ROBOT_DEVICE_PROGRAM_DATA_H_
