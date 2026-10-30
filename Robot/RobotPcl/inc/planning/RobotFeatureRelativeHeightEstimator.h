#ifndef _ROBOTPCL_FEATURE_RELATIVE_HEIGHT_ESTIMATOR_H_

#define _ROBOTPCL_FEATURE_RELATIVE_HEIGHT_ESTIMATOR_H_

#include "RobotExport.h"



#include "core/RobotColoredPointCloud.h"



#include <QString>



struct ROBOTPCL_API RobotFeatureRelativeHeightParams

{

    /// 特征周围取本体点的搜索半径（毫米，XY 平面）

    double neighborhoodRadiusMm = 15.0;

    /// 与特征点过近则视为特征本身，不计入本体（毫米）

    double featureExcludeRadiusMm = 1.5;

    int minFeaturePoints = 10;

    int minBodyPoints = 20;

};



struct ROBOTPCL_API RobotFeatureRelativeHeightResult

{

    bool success = false;

    QString message;

    /// 特征深度中位数（毫米，相机系 Z）

    double featureDepthMm = 0.0;

    /// 邻域本体深度中位数（毫米）

    double bodyDepthMm = 0.0;

    /// 相对高度 = 本体深度 − 特征深度（毫米）

    /// 正值：特征更靠近相机（凸起）；负值：特征更远离相机（凹坑）

    double relativeHeightMm = 0.0;

    int featurePointCount = 0;

    int bodyPointCount = 0;

};



/// 由特征点云与周围本体点云的深度差估计相对高度。

class ROBOTPCL_API RobotFeatureRelativeHeightEstimator

{

public:

    /// bodyCloud：完整点云（特征+本体）；featureCloud：某一特征块。

    static RobotFeatureRelativeHeightResult estimate(

        const RobotColoredPointCloud& bodyCloud,

        const RobotColoredPointCloud& featureCloud,

        const RobotFeatureRelativeHeightParams& params =

            RobotFeatureRelativeHeightParams());

};



#endif // _ROBOTPCL_FEATURE_RELATIVE_HEIGHT_ESTIMATOR_H_

