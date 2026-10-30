#include "planning/RobotFeatureRelativeHeightEstimator.h"



#include <pcl/point_types.h>

#include <pcl/search/kdtree.h>



#include <algorithm>

#include <cmath>

#include <set>

#include <vector>



namespace

{

double medianOf(std::vector<float> values)

{

    if (values.empty())

    {

        return 0.0;

    }

    const std::size_t mid = values.size() / 2;

    std::nth_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(mid), values.end());

    if (values.size() % 2 == 1)

    {

        return static_cast<double>(values[mid]);

    }

    const float upper = values[mid];

    std::nth_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(mid - 1), values.end());

    const float lower = values[mid - 1];

    return 0.5 * (static_cast<double>(lower) + static_cast<double>(upper));

}



bool isFiniteXyz(const pcl::PointXYZRGB& point)

{

    return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);

}

} // namespace



RobotFeatureRelativeHeightResult RobotFeatureRelativeHeightEstimator::estimate(

    const RobotColoredPointCloud& bodyCloud,

    const RobotColoredPointCloud& featureCloud,

    const RobotFeatureRelativeHeightParams& params)

{

    RobotFeatureRelativeHeightResult result;

    result.featurePointCount = featureCloud.pointCount();



    if (featureCloud.empty() || result.featurePointCount < params.minFeaturePoints)

    {

        result.message = QStringLiteral("特征点过少（%1，至少 %2）")

            .arg(result.featurePointCount)

            .arg(params.minFeaturePoints);

        return result;

    }

    if (bodyCloud.empty())

    {

        result.message = QStringLiteral("本体点云为空");

        return result;

    }



    std::vector<float> featureDepths;

    featureDepths.reserve(static_cast<std::size_t>(result.featurePointCount));

    for (const auto& point : featureCloud.cloud.points)

    {

        if (!isFiniteXyz(point))

        {

            continue;

        }

        featureDepths.push_back(point.z);

    }

    if (static_cast<int>(featureDepths.size()) < params.minFeaturePoints)

    {

        result.message = QStringLiteral("有效特征深度点过少");

        return result;

    }



    // 用 XY 平面 KdTree 在本体云上取邻域（深度差比 3D 半径更稳）。

    auto bodyXy = pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();

    bodyXy->reserve(static_cast<std::size_t>(bodyCloud.pointCount()));

    std::vector<int> bodyIndexMap;

    bodyIndexMap.reserve(static_cast<std::size_t>(bodyCloud.pointCount()));

    for (int index = 0; index < bodyCloud.pointCount(); ++index)

    {

        const auto& point = bodyCloud.cloud.points[static_cast<std::size_t>(index)];

        if (!isFiniteXyz(point))

        {

            continue;

        }

        pcl::PointXYZ xy;

        xy.x = point.x;

        xy.y = point.y;

        xy.z = 0.0f;

        bodyXy->push_back(xy);

        bodyIndexMap.push_back(index);

    }

    if (bodyXy->empty())

    {

        result.message = QStringLiteral("本体点云无有效点");

        return result;

    }



    auto tree = pcl::make_shared<pcl::search::KdTree<pcl::PointXYZ>>();

    tree->setInputCloud(bodyXy);



    const double radius = std::max(0.1, params.neighborhoodRadiusMm);

    const double excludeRadius = std::max(0.0, params.featureExcludeRadiusMm);

    const float excludeRadius2 = static_cast<float>(excludeRadius * excludeRadius);



    std::set<int> bodyNeighborSet;

    std::vector<int> nnIndices;

    std::vector<float> nnDistances;

    for (const auto& featurePoint : featureCloud.cloud.points)

    {

        if (!isFiniteXyz(featurePoint))

        {

            continue;

        }

        pcl::PointXYZ query;

        query.x = featurePoint.x;

        query.y = featurePoint.y;

        query.z = 0.0f;

        nnIndices.clear();

        nnDistances.clear();

        if (tree->radiusSearch(query, radius, nnIndices, nnDistances) <= 0)

        {

            continue;

        }

        for (int localIndex : nnIndices)

        {

            if (localIndex < 0 || localIndex >= static_cast<int>(bodyIndexMap.size()))

            {

                continue;

            }

            const int bodyIndex = bodyIndexMap[static_cast<std::size_t>(localIndex)];

            const auto& bodyPoint =

                bodyCloud.cloud.points[static_cast<std::size_t>(bodyIndex)];

            const float dx = bodyPoint.x - featurePoint.x;

            const float dy = bodyPoint.y - featurePoint.y;

            const float dz = bodyPoint.z - featurePoint.z;

            if ((dx * dx + dy * dy + dz * dz) <= excludeRadius2)

            {

                continue;

            }

            bodyNeighborSet.insert(bodyIndex);

        }

    }



    std::vector<float> bodyDepths;

    bodyDepths.reserve(bodyNeighborSet.size());

    for (int bodyIndex : bodyNeighborSet)

    {

        const auto& point = bodyCloud.cloud.points[static_cast<std::size_t>(bodyIndex)];

        bodyDepths.push_back(point.z);

    }

    result.bodyPointCount = static_cast<int>(bodyDepths.size());

    if (result.bodyPointCount < params.minBodyPoints)

    {

        result.message = QStringLiteral("邻域本体点过少（%1，至少 %2）。可增大邻域半径。")

            .arg(result.bodyPointCount)

            .arg(params.minBodyPoints);

        return result;

    }



    result.featureDepthMm = medianOf(std::move(featureDepths));

    result.bodyDepthMm = medianOf(std::move(bodyDepths));

    result.relativeHeightMm = result.bodyDepthMm - result.featureDepthMm;

    result.success = true;

    result.message = QStringLiteral(

        "相对高度 %1 mm（特征深度 %2 mm，本体深度 %3 mm；特征 %4 点，本体邻域 %5 点）")

        .arg(result.relativeHeightMm, 0, 'f', 2)

        .arg(result.featureDepthMm, 0, 'f', 2)

        .arg(result.bodyDepthMm, 0, 'f', 2)

        .arg(result.featurePointCount)

        .arg(result.bodyPointCount);

    return result;

}

