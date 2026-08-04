#ifndef _ROBOTCAMERACALIBRATION_CAMERA_MODEL_H_
#define _ROBOTCAMERACALIBRATION_CAMERA_MODEL_H_
#include "RobotExport.h"

#include "core/RobotTransform3d.h"
#include "core/RobotTypes.h"

#include <QString>
#include <vector>

struct ROBOTCAMERACALIBRATION_API RobotCameraIntrinsics
{
    double fx = 800.0;
    double fy = 800.0;
    double cx = 320.0;
    double cy = 240.0;
    double k1 = 0.0;
    double k2 = 0.0;
    double p1 = 0.0;
    double p2 = 0.0;

    void setImageSize(int width, int height);
    Point2d project(const Point3d& point) const;
    Point2d distort(const Point2d& normalized) const;
};

class ROBOTCAMERACALIBRATION_API RobotPnPSolver
{
public:
    struct Result
    {
        bool success = false;
        RobotTransform3d boardInCamera;
        double reprojectionError = 0.0;
        QString message;
    };

    static Result solve(
        const RobotCameraIntrinsics& intrinsics,
        const BoardParams& board,
        const std::vector<Point2d>& imagePoints);
};

#endif // _ROBOTCAMERACALIBRATION_CAMERA_MODEL_H_
