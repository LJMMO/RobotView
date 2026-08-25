#ifndef _ROBOTPROGRAMEXPORT_PYTHON_RUNNER_H_
#define _ROBOTPROGRAMEXPORT_PYTHON_RUNNER_H_
#include "RobotExport.h"

#include <QString>
#include <QStringList>

class ROBOTPROGRAMEXPORT_API RobotPythonProcessRunner
{
public:
    struct RunOptions
    {
        QString pythonExecutable;
        QString scriptPath;
        QStringList arguments;
        QString workingDirectory;
        int timeoutMs = 120000;
    };

    struct RunResult
    {
        int exitCode = -1;
        QString stdOut;
        QString stdErr;
        bool timedOut = false;
    };

    RunResult run(const RunOptions& options) const;
    static QString resolvePythonExecutable(const QString& configuredPath = QString());
};

#endif // _ROBOTPROGRAMEXPORT_PYTHON_RUNNER_H_
