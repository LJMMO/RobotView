#ifndef ROBOT_DEVICE_PROGRAM_DATA_H_
#define ROBOT_DEVICE_PROGRAM_DATA_H_

#include "RobotExport.h"
#include "simulation/RobotArmFrameSet.h"
#include "simulation/RobotArmProgramSet.h"
#include "simulation/RobotRobotProgram.h"

#include <QJsonArray>
#include <QJsonObject>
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

inline QString programEntryObjectId(const QString& deviceId, const QString& entryId)
{
    return QStringLiteral("__backend_program_%1_%2__").arg(deviceId, entryId);
}

inline QString frameObjectId(const QString& deviceId, const QString& frameId)
{
    return QStringLiteral("__backend_frame_%1_%2__").arg(deviceId, frameId);
}

inline QString programNodeObjectId(
    const QString& deviceId,
    const QString& entryId,
    const QString& pathKey)
{
    return QStringLiteral("__backend_pnode_%1_%2_%3__").arg(deviceId, entryId, pathKey);
}

/// 将程序集与坐标系注册表挂到数据管理器。
void ROBOTDEVICELIBRARY_API syncArmProgramData(
    RobotDataManager* manager,
    const QString& deviceId,
    const QString& armDisplayName,
    const RobotArmProgramSet& programSet,
    const RobotArmFrameSet& frameSet);

bool ROBOTDEVICELIBRARY_API loadArmProgramDataFromDataManager(
    RobotDataManager* manager,
    const QString& deviceId,
    RobotArmProgramSet& outProgramSet,
    RobotArmFrameSet& outFrameSet,
    QString* errorMessage = nullptr);

/// @deprecated 请使用 syncArmProgramData。
void ROBOTDEVICELIBRARY_API syncProgramSet(
    RobotDataManager* manager,
    const QString& deviceId,
    const QString& armDisplayName,
    const RobotArmProgramSet& programSet,
    const RobotArmFrameSet* frameSet = nullptr);

/// @deprecated 请使用 loadArmProgramDataFromDataManager。
bool ROBOTDEVICELIBRARY_API loadProgramSetFromDataManager(
    RobotDataManager* manager,
    const QString& deviceId,
    RobotArmProgramSet& outProgramSet,
    QString* errorMessage = nullptr);

/// 兼容：仅读取当前激活程序的指令列表。
bool ROBOTDEVICELIBRARY_API loadProgramFromDataManager(
    RobotDataManager* manager,
    const QString& deviceId,
    RobotRobotProgram& outProgram,
    QString* errorMessage = nullptr);

/// 单条指令的 JSON 表示。总线载荷编解码（阶段 3 录制、阶段 5 跨进程）需要它。
QJsonObject ROBOTDEVICELIBRARY_API instructionToJson(const RobotMotionInstruction& instruction);
RobotMotionInstruction ROBOTDEVICELIBRARY_API instructionFromJson(const QJsonObject& object);

QJsonArray ROBOTDEVICELIBRARY_API programToJson(const RobotRobotProgram& program);
bool ROBOTDEVICELIBRARY_API programFromJson(
    const QJsonArray& array,
    RobotRobotProgram& outProgram,
    QString* errorMessage = nullptr);

QJsonObject ROBOTDEVICELIBRARY_API frameSetToJson(const RobotArmFrameSet& frameSet);
bool ROBOTDEVICELIBRARY_API frameSetFromJson(
    const QJsonObject& object,
    RobotArmFrameSet& outFrameSet,
    QString* errorMessage = nullptr);

QJsonObject ROBOTDEVICELIBRARY_API armProgramBundleToJson(
    const RobotArmProgramSet& programSet,
    const RobotArmFrameSet& frameSet);
bool ROBOTDEVICELIBRARY_API armProgramBundleFromJson(
    const QJsonObject& object,
    RobotArmProgramSet& outProgramSet,
    RobotArmFrameSet& outFrameSet,
    QString* errorMessage = nullptr);

void ROBOTDEVICELIBRARY_API migrateFrameSetToolsFromLegacyWorld(
    RobotArmFrameSet& frameSet,
    const Pose6d& flangeInBase);

void ROBOTDEVICELIBRARY_API migrateProgramSetMotionTargets(
    RobotArmProgramSet& programSet,
    const RobotArmFrameSet& frameSet,
    const Pose6d& flangeInBase);

void ROBOTDEVICELIBRARY_API migrateArmProgramBundle(
    RobotArmProgramSet& programSet,
    RobotArmFrameSet& frameSet,
    const Pose6d& flangeInBase);

QJsonObject ROBOTDEVICELIBRARY_API programSetToJson(const RobotArmProgramSet& programSet);
bool ROBOTDEVICELIBRARY_API programSetFromJson(
    const QJsonObject& object,
    RobotArmProgramSet& outProgramSet,
    QString* errorMessage = nullptr);

/// @deprecated 请使用 syncProgramSet。
inline void syncProgramTree(
    RobotDataManager* manager,
    const QString& deviceId,
    const QString& armDisplayName,
    const RobotRobotProgram& program)
{
    RobotArmProgramSet set = RobotArmProgramSet::createDefault();
    if (RobotArmProgramEntry* entry = set.findEntry(RobotArmProgramSet::mainProgramId()))
    {
        entry->program = program;
    }
    syncProgramSet(manager, deviceId, armDisplayName, set);
}
}

#endif // ROBOT_DEVICE_PROGRAM_DATA_H_
