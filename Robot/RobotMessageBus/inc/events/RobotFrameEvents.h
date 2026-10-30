#ifndef _ROBOTMESSAGEBUS_FRAME_EVENTS_H_
#define _ROBOTMESSAGEBUS_FRAME_EVENTS_H_
#include "RobotExport.h"

#include "simulation/RobotArmFrameSet.h"

#include <QMetaType>
#include <QString>

struct RobotArmFrameUpdatedEvent
{
    QString armId;
    RobotArmFrameEntry entry;
};
Q_DECLARE_METATYPE(RobotArmFrameUpdatedEvent)

#endif
