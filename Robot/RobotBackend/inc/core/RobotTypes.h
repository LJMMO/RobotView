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

struct ROBOTBACKEND_API BoardParams
{
    int cols = 10;
    int rows = 7;
    double squareSizeMm = 25.0;

    int innerCornerCols() const { return cols - 1; }
    int innerCornerRows() const { return rows - 1; }
    int innerCornerCount() const { return innerCornerCols() * innerCornerRows(); }
};

struct ROBOTBACKEND_API Pose6d
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double rx = 0.0;
    double ry = 0.0;
    double rz = 0.0;
};

struct ROBOTBACKEND_API Point2d
{
    double x = 0.0;
    double y = 0.0;
};

struct ROBOTBACKEND_API Point3d
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

QString ROBOTBACKEND_API calibrationTypeToString(CalibrationType type);
CalibrationType ROBOTBACKEND_API calibrationTypeFromString(const QString& text);

QString ROBOTBACKEND_API robotEulerTypeToString(RobotEulerType type);
RobotEulerType ROBOTBACKEND_API robotEulerTypeFromString(const QString& text);
QString ROBOTBACKEND_API robotEulerTypeDisplayName(RobotEulerType type);

#endif // _ROBOTBACKEND_TYPES_H_
