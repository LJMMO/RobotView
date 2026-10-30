#ifndef _ROBOTBACKEND_PROPERTY_SELECTION_H_
#define _ROBOTBACKEND_PROPERTY_SELECTION_H_

#include "msg/RobotPropertyPayload.h"

#include <QMetaType>
#include <QString>

struct RobotPropertySelection
{
    RobotPropertyPayload payload;
    QString sourceModuleId;
};

Q_DECLARE_METATYPE(RobotPropertySelection)

#endif
