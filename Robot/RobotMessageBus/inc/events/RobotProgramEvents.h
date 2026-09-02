#ifndef _ROBOTMESSAGEBUS_PROGRAM_EVENTS_H_
#define _ROBOTMESSAGEBUS_PROGRAM_EVENTS_H_
#include "RobotExport.h"

#include "simulation/RobotMotionInstruction.h"

#include <QMetaType>
#include <QString>

struct RobotProgramInstructionUpdatedEvent
{
    QString armId;
    int index = -1;
    RobotMotionInstruction instruction;
};
Q_DECLARE_METATYPE(RobotProgramInstructionUpdatedEvent)

#endif
