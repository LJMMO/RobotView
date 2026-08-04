#ifndef _ROBOTCAMERACALIBRATION_CALIBRATION_SAMPLE_STORE_H_

#define _ROBOTCAMERACALIBRATION_CALIBRATION_SAMPLE_STORE_H_



#include "calibration/RobotCalibrationSample.h"

#include "core/RobotTypes.h"



#include <QString>

#include <vector>



class ROBOTCAMERACALIBRATION_API RobotCalibrationSampleStore

{

public:

    static QString sampleFilePath();

    static bool save(CalibrationType type, const std::vector<RobotCalibrationSample>& samples, QString& message);

    static bool load(CalibrationType& type, std::vector<RobotCalibrationSample>& samples, QString& message);

};



#endif // _ROBOTCAMERACALIBRATION_CALIBRATION_SAMPLE_STORE_H_

