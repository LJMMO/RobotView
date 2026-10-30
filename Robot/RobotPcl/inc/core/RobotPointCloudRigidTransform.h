#ifndef _ROBOTPCL_POINT_CLOUD_RIGID_TRANSFORM_H_
#define _ROBOTPCL_POINT_CLOUD_RIGID_TRANSFORM_H_
#include "RobotExport.h"

#include "core/RobotColoredPointCloud.h"
#include "core/RobotTransform3d.h"

class ROBOTPCL_API RobotPointCloudRigidTransform
{
public:
    /// 左乘刚体变换。点做完整变换，法向只旋转。
    static RobotColoredPointCloud apply(
        const RobotColoredPointCloud& input,
        const RobotTransform3d& transform);
};

#endif // _ROBOTPCL_POINT_CLOUD_RIGID_TRANSFORM_H_
