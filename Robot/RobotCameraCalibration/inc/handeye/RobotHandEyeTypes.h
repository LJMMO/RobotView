#ifndef _ROBOTCAMERACALIBRATION_HAND_EYE_TYPES_H_
#define _ROBOTCAMERACALIBRATION_HAND_EYE_TYPES_H_
#include "RobotExport.h"

namespace handeye
{

enum class HandEyeMode
{
    EyeInHand = 0,
    EyeToHand
};

enum class CalibPattern
{
    Chessboard,
    CirclesSymmetric,
    CirclesAsymmetric
};

struct ROBOTCAMERACALIBRATION_API RobotCalibBoardConfig
{
    CalibPattern pattern = CalibPattern::Chessboard;
    HandEyeMode mode = HandEyeMode::EyeToHand;
    int cols = 9;
    int rows = 6;
    double squareSizeMm = 25.0;
};

} // namespace handeye

#endif // _ROBOTCAMERACALIBRATION_HAND_EYE_TYPES_H_
