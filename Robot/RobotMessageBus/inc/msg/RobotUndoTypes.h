#ifndef _ROBOTBACKEND_UNDO_TYPES_H_
#define _ROBOTBACKEND_UNDO_TYPES_H_
#include "RobotExport.h"

#include "msg/RobotPropertyPayload.h"

#include <QJsonObject>
#include <QMetaType>
#include <QString>

/// 撤销/重做时注入总线的来源标识。录制器与跨进程桥接器跳过它们，避免自我放大�?
ROBOTMESSAGEBUS_API QString robotUndoSourceId();
ROBOTMESSAGEBUS_API QString robotRedoSourceId();
ROBOTMESSAGEBUS_API QString robotStationCommitSourceId();
ROBOTMESSAGEBUS_API bool robotIsUndoRedoSource(const QString& sourceModuleId);
ROBOTMESSAGEBUS_API bool robotIsStationCommitSource(const QString& sourceModuleId);

/// 机械臂增删的可逆快照：设备 JSON + 程序/坐标系包（不�?Tier2 句柄）�?
struct RobotArmMutationSnapshot
{
    QString armId;
    QJsonObject armStateJson;
    QJsonObject programBundleJson;

    bool isValid() const { return !armId.isEmpty(); }
};
Q_DECLARE_METATYPE(RobotArmMutationSnapshot)

/// 单条撤销记录�?
struct RobotUndoRecord
{
    QString commandId;
    QString topic;
    QString targetKey;
    QString mergeKey;
    QString description;
    RobotPropertyPayload before;
    RobotPropertyPayload after;
    /// 非对�?inverse：为空则 undo �?topic + before，redo �?topic + after�?
    QString undoTopic;
    RobotPropertyPayload undoPayload;
    QString redoTopic;
    RobotPropertyPayload redoPayload;
};

namespace RobotUndoCommandIds
{
inline const QString PropertyCommitPrefix = QStringLiteral("property.commit.");
inline const QString ArmImport = QStringLiteral("arm.import");
inline const QString ArmRemove = QStringLiteral("arm.remove");
inline const QString WaypointAdd = QStringLiteral("waypoint.add");
inline const QString WaypointRemove = QStringLiteral("waypoint.remove");
inline const QString WaypointTransform = QStringLiteral("waypoint.transform");
inline const QString JointsEdit = QStringLiteral("joints.edit");
inline const QString ViewportView = QStringLiteral("viewport.view");
} // namespace RobotUndoCommandIds

namespace RobotUndoLimits
{
/// 撤销栈最大深度；超出时丢弃最早记录，仅保留最近操作�?
inline constexpr int MaxUndoSteps = 5;
} // namespace RobotUndoLimits

#endif
