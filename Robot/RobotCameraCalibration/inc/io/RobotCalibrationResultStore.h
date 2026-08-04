#ifndef _ROBOTCAMERACALIBRATION_CALIBRATION_RESULT_STORE_H_
#define _ROBOTCAMERACALIBRATION_CALIBRATION_RESULT_STORE_H_
#include "RobotExport.h"

#include "calibration/RobotHandEyeEngine.h"
#include "core/RobotTransform3d.h"
#include "core/RobotTypes.h"

#include <QString>

class ROBOTCAMERACALIBRATION_API RobotCalibrationResultStore
{
public:
    static QString resultDirectory();
    static QString latestResultFilePath();
    static bool saveLatest(
        CalibrationType type,
        const RobotTransform3d& transform,
        const RobotHandEyeEngine::CalibrateResult& result,
        int sampleCount,
        QString& message);
};

#endif // _ROBOTCAMERACALIBRATION_CALIBRATION_RESULT_STORE_H_
