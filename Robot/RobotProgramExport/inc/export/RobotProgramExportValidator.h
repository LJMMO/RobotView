#ifndef _ROBOTPROGRAMEXPORT_VALIDATOR_H_
#define _ROBOTPROGRAMEXPORT_VALIDATOR_H_
#include "RobotExport.h"

#include "export/RobotProgramExportOptions.h"

#include <QStringList>

class ROBOTPROGRAMEXPORT_API RobotProgramExportValidator
{
public:
    QStringList validate(const RobotProgramExportRequest& request) const;
};

#endif // _ROBOTPROGRAMEXPORT_VALIDATOR_H_
