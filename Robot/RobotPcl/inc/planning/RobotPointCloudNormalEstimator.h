#ifndef _ROBOTPCL_POINT_CLOUD_NORMAL_ESTIMATOR_H_

#define _ROBOTPCL_POINT_CLOUD_NORMAL_ESTIMATOR_H_

#include "RobotExport.h"



#include "core/RobotColoredPointCloud.h"



#include <QString>



struct ROBOTPCL_API RobotPointCloudNormalEstimateParams

{

    /// K 邻域（优先）；<=0 时改用半径搜索

    int kSearch = 20;

    /// 半径搜索（毫米），仅当 kSearch<=0 时生效

    double radiusMm = 10.0;

    bool flipNormals = false;

    /// 将法向统一朝向视点（默认相机原点）

    bool orientTowardViewpoint = true;

    float viewpointX = 0.0f;

    float viewpointY = 0.0f;

    float viewpointZ = 0.0f;

    int minPoints = 10;

};



struct ROBOTPCL_API RobotPointCloudNormalEstimateResult

{

    bool success = false;

    QString message;

    int inputPointCount = 0;

    int validNormalCount = 0;

};



class ROBOTPCL_API RobotPointCloudNormalEstimator

{

public:

    /// 就地写入 cloud.normals（与 XYZ 等长）；使用 PCL NormalEstimation。

    static RobotPointCloudNormalEstimateResult estimate(

        RobotColoredPointCloud& cloud,

        const RobotPointCloudNormalEstimateParams& params = RobotPointCloudNormalEstimateParams());

};



#endif // _ROBOTPCL_POINT_CLOUD_NORMAL_ESTIMATOR_H_

