#include "station/RobotMessageTrafficPolicy.h"

#include "msg/RobotMessageTopics.h"

#include <QDebug>

QString RobotMessageTrafficPolicy::classifyTopic(const QString& topic)
{
    if (topic.startsWith(QStringLiteral("data/")))
    {
        return RobotMessageTrafficClass::BulkId;
    }
    if (topic.startsWith(QStringLiteral("render/")) || topic.startsWith(QStringLiteral("osg/")))
    {
        return RobotMessageTrafficClass::Render;
    }
    return RobotMessageTrafficClass::Control;
}

bool RobotMessageTrafficPolicy::isBusAllowed(const QString& topic)
{
    return classifyTopic(topic) != RobotMessageTrafficClass::Render;
}

bool RobotMessageTrafficPolicy::warnIfDisallowed(const QString& topic, const QString& sourceModuleId)
{
    Q_UNUSED(sourceModuleId);
    if (isBusAllowed(topic))
    {
        return false;
    }

    qWarning().noquote() << QStringLiteral("[MessageTrafficPolicy] topic not allowed on bus:") << topic;
    return true;
}
