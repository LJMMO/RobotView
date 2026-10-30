#ifndef _ROBOTPROGRAMEXPORT_SERVICE_H_
#define _ROBOTPROGRAMEXPORT_SERVICE_H_
#include "RobotExport.h"

#include "export/RobotProgramExportOptions.h"

class ROBOTPROGRAMEXPORT_API RobotProgramExportService
{
public:
    RobotProgramExportService();

    QStringList validate(const RobotProgramExportRequest& request) const;
    RobotProgramExportResult exportProgram(const RobotProgramExportRequest& request) const;

private:
    bool writeJobJson(const RobotExportJob& job, const QString& filePath, QString* errorMessage) const;
    bool collectManifestFiles(const QString& manifestPath, QStringList* outputFiles, QString* errorMessage) const;
};

#endif // _ROBOTPROGRAMEXPORT_SERVICE_H_
