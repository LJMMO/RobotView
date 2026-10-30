#ifndef ROBOT_ROBWORK_RUNTIME_H_
#define ROBOT_ROBWORK_RUNTIME_H_

#include "RobotExport.h"

#include <QString>

/// True when this DLL was built with ROBOT_HAS_ROBWORK and RobWork core linked.
bool ROBOTROBWORK_API robotRobWorkIsAvailable();

/// RobWork package version string (empty when unavailable).
QString ROBOTROBWORK_API robotRobWorkVersion();

/// Git revision embedded in RobWorkConfig.hpp (empty when unavailable).
QString ROBOTROBWORK_API robotRobWorkRevision();

/// Lightweight smoke check: constructs a RobWork Q vector when available.
bool ROBOTROBWORK_API robotRobWorkSmokeTest(QString* errorMessage = nullptr);

#endif // ROBOT_ROBWORK_RUNTIME_H_
