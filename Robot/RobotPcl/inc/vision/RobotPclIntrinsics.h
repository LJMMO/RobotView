#ifndef _ROBOTPCL_INTRINSICS_H_
#define _ROBOTPCL_INTRINSICS_H_
#include "RobotExport.h"

// Minimal pinhole intrinsics for depth back-projection (meters).
struct ROBOTPCL_API RobotPclIntrinsics
{
    double fx = 800.0;
    double fy = 800.0;
    double cx = 320.0;
    double cy = 240.0;
};

#endif // _ROBOTPCL_INTRINSICS_H_
