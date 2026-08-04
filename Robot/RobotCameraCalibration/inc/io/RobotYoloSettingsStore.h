#ifndef _ROBOTCAMERACALIBRATION_YOLO_SETTINGS_STORE_H_
#define _ROBOTCAMERACALIBRATION_YOLO_SETTINGS_STORE_H_
#include "RobotExport.h"

#include "vision/RobotCameraModel.h"

#include <QString>

struct ROBOTCAMERACALIBRATION_API RobotYoloUiSettings
{
    RobotCameraIntrinsics intrinsics;
    double depthScale = 0.001;
};

class ROBOTCAMERACALIBRATION_API RobotYoloSettingsStore
{
public:
    static QString settingsFilePath();
    static bool ensureDirectoryExists();
    static bool save(const RobotYoloUiSettings& settings);
    static bool load(RobotYoloUiSettings& settings);
};

#endif // _ROBOTCAMERACALIBRATION_YOLO_SETTINGS_STORE_H_
