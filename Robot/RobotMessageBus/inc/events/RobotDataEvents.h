#ifndef _ROBOTMESSAGEBUS_DATA_EVENTS_H_
#define _ROBOTMESSAGEBUS_DATA_EVENTS_H_
#include "RobotExport.h"

#include <QMetaType>
#include <QString>

struct RobotDataPointCloudReadyEvent
{
    QString modelId;
};
Q_DECLARE_METATYPE(RobotDataPointCloudReadyEvent)

struct RobotCommandExportProgramRequest
{
    QString armId;
};
Q_DECLARE_METATYPE(RobotCommandExportProgramRequest)

#endif
