#ifndef _ROBOTPROGRAMEXPORT_EXPORT_OPTIONS_H_
#define _ROBOTPROGRAMEXPORT_EXPORT_OPTIONS_H_
#include "RobotExport.h"

#include "export/RobotExportIntermediate.h"

#include "simulation/RobotArmFrameSet.h"
#include "simulation/RobotArmProgramSet.h"

#include <memory>

class RobotArmDevice;

struct ROBOTPROGRAMEXPORT_API RobotProgramExportOptions
{
    bool exportActiveProgramOnly = true;
    RobotExportPose frame;
    RobotExportPose tool;
    QString pythonExecutable;
    QString postsDirectory;
    QString runnerScriptPath;
};

struct ROBOTPROGRAMEXPORT_API RobotProgramExportRequest
{
    QString armDeviceId;
    QString armDisplayName;
    RobotArmProgramSet programSet;
    RobotArmFrameSet frameSet;
    QString postProcessorId;
    QString outputDirectory;
    QString mainProgramName;
    RobotProgramExportOptions options;
    std::shared_ptr<RobotArmDevice> arm;
};

struct ROBOTPROGRAMEXPORT_API RobotProgramExportResult
{
    bool success = false;
    QString errorMessage;
    QString logText;
    QStringList outputFiles;
    QString generatedJobPath;
    QString generatedScriptPath;
};

#endif // _ROBOTPROGRAMEXPORT_EXPORT_OPTIONS_H_
