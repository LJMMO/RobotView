#ifndef _ROBOTPROGRAMEXPORT_EXPORT_JOB_JSON_H_
#define _ROBOTPROGRAMEXPORT_EXPORT_JOB_JSON_H_
#include "RobotExport.h"

#include "export/RobotExportIntermediate.h"

#include <QJsonObject>

ROBOTPROGRAMEXPORT_API QJsonObject robotProgramExportJobToJson(const RobotExportJob& job);

#endif // _ROBOTPROGRAMEXPORT_EXPORT_JOB_JSON_H_
