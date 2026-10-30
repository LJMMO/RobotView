#ifndef _ROBOTBACKEND_TYPES_H_
#define _ROBOTBACKEND_TYPES_H_
#include "RobotExport.h"

#include <QString>
#include <vector>

enum class CalibrationType
{
    EyeInHand,
    EyeToHand
};

enum class RobotEulerType
{
    FixedRxRyRz,
    DynamicRxRyRz,
    FixedRxRzRy,
    DynamicRxRzRy,
    FixedRyRxRz,
    DynamicRyRxRz,
    FixedRyRzRx,
    DynamicRyRzRx,
    FixedRzRxRy,
    DynamicRzRxRy,
    FixedRzRyRx,
    DynamicRzRyRx,
    RotationVector
};

struct BoardParams
{
    int cols = 10;
    int rows = 7;
    double squareSizeMm = 25.0;

    int innerCornerCols() const { return cols - 1; }
    int innerCornerRows() const { return rows - 1; }
    int innerCornerCount() const { return innerCornerCols() * innerCornerRows(); }
};

struct Pose6d
{
    /// 平移为毫米，姿态为度。
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double rx = 0.0;
    double ry = 0.0;
    double rz = 0.0;
};

struct Point2d
{
    double x = 0.0;
    double y = 0.0;
};

struct Point3d
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

ROBOTBACKEND_API QString calibrationTypeToString(CalibrationType type);
ROBOTBACKEND_API CalibrationType calibrationTypeFromString(const QString& text);

ROBOTBACKEND_API QString robotEulerTypeToString(RobotEulerType type);
ROBOTBACKEND_API RobotEulerType robotEulerTypeFromString(const QString& text);
ROBOTBACKEND_API QString robotEulerTypeDisplayName(RobotEulerType type);

#endif // _ROBOTBACKEND_TYPES_H_
