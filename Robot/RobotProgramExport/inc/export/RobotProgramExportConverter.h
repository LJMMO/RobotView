#ifndef _ROBOTPROGRAMEXPORT_CONVERTER_H_
#define _ROBOTPROGRAMEXPORT_CONVERTER_H_
#include "RobotExport.h"

#include "export/RobotExportIntermediate.h"
#include "export/RobotProgramExportOptions.h"

#include <memory>

class RobotArmDevice;
class RobotProgramKinematicsResolver;
class RobotPostProcessorCatalog;

class ROBOTPROGRAMEXPORT_API RobotProgramExportConverter
{
public:
    bool convert(
        const RobotProgramExportRequest& request,
        const RobotPostProcessorCatalog& catalog,
        RobotExportJob* outJob,
        QStringList* warnings,
        QString* errorMessage) const;

private:
    bool convertProgram(
        const RobotArmProgramEntry& entry,
        bool isMain,
        const RobotProgramExportRequest& request,
        RobotProgramKinematicsResolver& resolver,
        RobotExportProgram* outProgram,
        QStringList* warnings,
        QString* errorMessage) const;
};

#endif // _ROBOTPROGRAMEXPORT_CONVERTER_H_
