#ifndef _ROBOTCAMERACALIBRATION_CALIBRATION_SETTINGS_STORE_H_
#define _ROBOTCAMERACALIBRATION_CALIBRATION_SETTINGS_STORE_H_
#include "RobotExport.h"

#include "core/RobotTypes.h"
#include "vision/RobotCameraModel.h"

#include <QString>

struct ROBOTCAMERACALIBRATION_API RobotCalibrationUiSettings
{
    CalibrationType calibrationType = CalibrationType::EyeInHand;
    BoardParams board;
    RobotCameraIntrinsics intrinsics;
    RobotEulerType robotEulerType = RobotEulerType::FixedRxRyRz;
    QString lastImagePath;
};

class ROBOTCAMERACALIBRATION_API RobotCalibrationSettingsStore
{
public:
    static QString settingsDirectory();
    static QString settingsFilePath();
    static bool ensureDirectoryExists();
    static bool save(const RobotCalibrationUiSettings& settings);
    static bool load(RobotCalibrationUiSettings& settings);
};

#endif // _ROBOTCAMERACALIBRATION_CALIBRATION_SETTINGS_STORE_H_
