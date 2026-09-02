#ifndef _ROBOTMESSAGEBUS_TRAFFIC_POLICY_H_
#define _ROBOTMESSAGEBUS_TRAFFIC_POLICY_H_
#include "RobotExport.h"

#include <QString>

namespace RobotMessageTrafficClass
{
inline const QString Control = QStringLiteral("control");
inline const QString BulkId = QStringLiteral("bulkId");
inline const QString Render = QStringLiteral("render");
} // namespace RobotMessageTrafficClass

/// A/B/C 流量治理：控制流可上总线，大数据只传 ID，渲染流禁止上总线。
class ROBOTMESSAGEBUS_API RobotMessageTrafficPolicy
{
public:
    static QString classifyTopic(const QString& topic);
    static bool isBusAllowed(const QString& topic);
    static bool warnIfDisallowed(const QString& topic, const QString& sourceModuleId);
};

#endif
