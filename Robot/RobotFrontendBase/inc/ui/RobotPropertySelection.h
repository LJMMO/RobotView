#ifndef _ROBOTFRONTENDBASE_PROPERTY_SELECTION_H_
#define _ROBOTFRONTENDBASE_PROPERTY_SELECTION_H_

#include "ui/RobotPropertyPayload.h"

#include <QMetaType>
#include <QString>

struct RobotPropertySelection
{
    RobotPropertyPayload payload;
    QString sourceModuleId;
};

Q_DECLARE_METATYPE(RobotPropertySelection)

#endif
