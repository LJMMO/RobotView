#include "planning/RobotPointCloudNormalEstimator.h"



#include <pcl/features/normal_3d.h>

#include <pcl/search/kdtree.h>



#include <cmath>



RobotPointCloudNormalEstimateResult RobotPointCloudNormalEstimator::estimate(

    RobotColoredPointCloud& cloud,

    const RobotPointCloudNormalEstimateParams& params)

{

    RobotPointCloudNormalEstimateResult result;

    result.inputPointCount = cloud.pointCount();



    if (cloud.empty() || result.inputPointCount < params.minPoints)

    {

        result.message = QStringLiteral("有效点数不足（需要至少 %1 点）").arg(params.minPoints);

        return result;

    }



    auto input = pcl::make_shared<pcl::PointCloud<pcl::PointXYZRGB>>(cloud.cloud);

    pcl::NormalEstimation<pcl::PointXYZRGB, pcl::Normal> ne;

    ne.setInputCloud(input);

    auto tree = pcl::make_shared<pcl::search::KdTree<pcl::PointXYZRGB>>();

    ne.setSearchMethod(tree);



    if (params.kSearch > 0)

    {

        ne.setKSearch(params.kSearch);

    }

    else

    {

        const float radius = static_cast<float>(std::max(1e-4, params.radiusMm));

        ne.setRadiusSearch(radius);

    }



    if (params.orientTowardViewpoint)

    {

        ne.setViewPoint(params.viewpointX, params.viewpointY, params.viewpointZ);

    }



    pcl::PointCloud<pcl::Normal> normals;

    ne.compute(normals);



    if (normals.empty() || normals.size() != cloud.cloud.size())

    {

        cloud.clearNormals();

        result.message = QStringLiteral("法向估计失败：输出点数不匹配");

        return result;

    }



    int validCount = 0;

    for (auto& n : normals.points)

    {

        if (!std::isfinite(n.normal_x) || !std::isfinite(n.normal_y) || !std::isfinite(n.normal_z))

        {

            n.normal_x = 0.0f;

            n.normal_y = 0.0f;

            n.normal_z = 0.0f;

            continue;

        }

        if (params.flipNormals)

        {

            n.normal_x = -n.normal_x;

            n.normal_y = -n.normal_y;

            n.normal_z = -n.normal_z;

        }

        ++validCount;

    }



    if (validCount < params.minPoints)

    {

        cloud.clearNormals();

        result.message = QStringLiteral("有效法向过少（%1）").arg(validCount);

        return result;

    }



    cloud.normals = std::move(normals);

    result.success = true;

    result.validNormalCount = validCount;

    result.message = QStringLiteral("法向估计完成：%1 / %2 点有效")

        .arg(validCount)

        .arg(result.inputPointCount);

    return result;

}

