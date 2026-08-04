#include "planning/RobotSurfaceRasterPlanner.h"

#include "core/RobotTransform3d.h"

// 统一使用 PCL 自带 Eigen（由 RobotPcl.props 把 PclEigenInclude 放在最前）。
#include <pcl/common/centroid.h>
#include <pcl/common/pca.h>
#include <pcl/features/normal_3d.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/search/kdtree.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace
{
bool isFeatureRgb(std::uint8_t r, std::uint8_t g, std::uint8_t b)
{
    (void)b;
    return r >= 200 && g <= 80;
}

pcl::PointCloud<pcl::PointXYZRGB>::Ptr extractWorkingCloud(
    const RobotColoredPointCloud& input,
    bool featurePointsOnly)
{
    auto cloud = pcl::make_shared<pcl::PointCloud<pcl::PointXYZRGB>>();
    cloud->reserve(static_cast<std::size_t>(std::max(0, input.pointCount())));
    for (const auto& point : input.cloud.points)
    {
        if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z))
        {
            continue;
        }
        if (featurePointsOnly && !isFeatureRgb(point.r, point.g, point.b))
        {
            continue;
        }
        cloud->push_back(point);
    }
    return cloud;
}

pcl::PointCloud<pcl::PointXYZRGB>::Ptr downsample(
    const pcl::PointCloud<pcl::PointXYZRGB>::Ptr& input,
    double leaf)
{
    if (!input || input->empty() || leaf <= 1e-6)
    {
        return input;
    }

    pcl::VoxelGrid<pcl::PointXYZRGB> voxel;
    voxel.setInputCloud(input);
    voxel.setLeafSize(
        static_cast<float>(leaf),
        static_cast<float>(leaf),
        static_cast<float>(leaf));
    auto output = pcl::make_shared<pcl::PointCloud<pcl::PointXYZRGB>>();
    voxel.filter(*output);
    return output;
}

pcl::PointCloud<pcl::PointXYZRGB>::Ptr removeOutliers(
    const pcl::PointCloud<pcl::PointXYZRGB>::Ptr& input)
{
    if (!input || input->size() < 20)
    {
        return input;
    }

    pcl::StatisticalOutlierRemoval<pcl::PointXYZRGB> sor;
    sor.setInputCloud(input);
    sor.setMeanK(20);
    sor.setStddevMulThresh(1.5);
    auto output = pcl::make_shared<pcl::PointCloud<pcl::PointXYZRGB>>();
    sor.filter(*output);
    return output->empty() ? input : output;
}

bool computePcaFrame(
    const pcl::PointCloud<pcl::PointXYZRGB>::Ptr& cloud,
    Eigen::Vector3f& origin,
    Eigen::Vector3f& axisU,
    Eigen::Vector3f& axisV,
    Eigen::Vector3f& axisN)
{
    if (!cloud || cloud->size() < 3)
    {
        return false;
    }

    pcl::PCA<pcl::PointXYZRGB> pca;
    pca.setInputCloud(cloud);
    origin = pca.getMean().head<3>();
    const Eigen::Matrix3f ev = pca.getEigenVectors();
    // 特征值降序：col0 主方向，col2 最小方差 ≈ 法向
    axisU = ev.col(0).normalized();
    axisV = ev.col(1).normalized();
    axisN = ev.col(2).normalized();
    if (axisN.dot(Eigen::Vector3f(0.0f, 0.0f, 1.0f)) < 0.0f)
    {
        axisN = -axisN;
        axisV = -axisV;
    }
    return true;
}

void refineNormalFromNeighbors(
    const pcl::PointCloud<pcl::PointXYZRGB>::Ptr& cloud,
    Eigen::Vector3f& axisN)
{
    if (!cloud || cloud->size() < 10)
    {
        return;
    }

    pcl::NormalEstimation<pcl::PointXYZRGB, pcl::Normal> ne;
    ne.setInputCloud(cloud);
    auto tree = pcl::make_shared<pcl::search::KdTree<pcl::PointXYZRGB>>();
    ne.setSearchMethod(tree);
    ne.setKSearch(20);
    pcl::PointCloud<pcl::Normal> normals;
    ne.compute(normals);
    if (normals.empty())
    {
        return;
    }

    Eigen::Vector3f sum = Eigen::Vector3f::Zero();
    int count = 0;
    for (const auto& n : normals.points)
    {
        if (!std::isfinite(n.normal_x) || !std::isfinite(n.normal_y) || !std::isfinite(n.normal_z))
        {
            continue;
        }
        Eigen::Vector3f v(n.normal_x, n.normal_y, n.normal_z);
        if (v.dot(axisN) < 0.0f)
        {
            v = -v;
        }
        sum += v;
        ++count;
    }
    if (count > 0 && sum.norm() > 1e-6f)
    {
        axisN = sum.normalized();
    }
}

Pose6d makeToolPose(
    const Eigen::Vector3f& position,
    const Eigen::Vector3f& axisU,
    const Eigen::Vector3f& axisN,
    bool flipNormal)
{
    Eigen::Vector3f z = flipNormal ? axisN : (-axisN);
    if (z.norm() < 1e-6f)
    {
        z = Eigen::Vector3f(0.0f, 0.0f, -1.0f);
    }
    z.normalize();

    Eigen::Vector3f x = axisU - axisU.dot(z) * z;
    if (x.norm() < 1e-6f)
    {
        x = Eigen::Vector3f(1.0f, 0.0f, 0.0f).cross(z);
        if (x.norm() < 1e-6f)
        {
            x = Eigen::Vector3f(0.0f, 1.0f, 0.0f).cross(z);
        }
    }
    x.normalize();
    Eigen::Vector3f y = z.cross(x).normalized();
    x = y.cross(z).normalized();

    std::array<double, 9> rotation = {
        static_cast<double>(x.x()), static_cast<double>(y.x()), static_cast<double>(z.x()),
        static_cast<double>(x.y()), static_cast<double>(y.y()), static_cast<double>(z.y()),
        static_cast<double>(x.z()), static_cast<double>(y.z()), static_cast<double>(z.z())};
    std::array<double, 3> translation = {
        static_cast<double>(position.x()),
        static_cast<double>(position.y()),
        static_cast<double>(position.z())};
    return RobotTransform3d::fromRt(rotation, translation).toPose();
}
} // namespace

RobotSurfaceRasterPlanResult RobotSurfaceRasterPlanner::plan(
    const RobotColoredPointCloud& cloud,
    const RobotSurfaceRasterPlanParams& params)
{
    RobotSurfaceRasterPlanResult result;
    result.inputPointCount = cloud.pointCount();

    auto working = extractWorkingCloud(cloud, params.featurePointsOnly);
    if (!working || static_cast<int>(working->size()) < params.minPoints)
    {
        result.message = QStringLiteral("有效点数不足（需要至少 %1 点）").arg(params.minPoints);
        return result;
    }

    working = downsample(working, params.voxelLeafMeters);
    working = removeOutliers(working);
    result.usedPointCount = working ? static_cast<int>(working->size()) : 0;
    if (!working || result.usedPointCount < params.minPoints)
    {
        result.message = QStringLiteral("滤波后点数不足");
        return result;
    }

    Eigen::Vector3f origin;
    Eigen::Vector3f axisU;
    Eigen::Vector3f axisV;
    Eigen::Vector3f axisN;
    if (!computePcaFrame(working, origin, axisU, axisV, axisN))
    {
        result.message = QStringLiteral("PCA 坐标系估计失败");
        return result;
    }
    refineNormalFromNeighbors(working, axisN);
    axisV = axisN.cross(axisU).normalized();
    axisU = axisV.cross(axisN).normalized();

    float minU = std::numeric_limits<float>::max();
    float maxU = std::numeric_limits<float>::lowest();
    float minV = std::numeric_limits<float>::max();
    float maxV = std::numeric_limits<float>::lowest();
    for (const auto& point : working->points)
    {
        const Eigen::Vector3f p(point.x, point.y, point.z);
        const Eigen::Vector3f d = p - origin;
        minU = std::min(minU, d.dot(axisU));
        maxU = std::max(maxU, d.dot(axisU));
        minV = std::min(minV, d.dot(axisV));
        maxV = std::max(maxV, d.dot(axisV));
    }

    const double lineSpacing = std::max(1e-4, params.lineSpacingMeters);
    const double pointSpacing = std::max(1e-4, params.pointSpacingMeters);
    const int lineCount = std::max(1, static_cast<int>(std::floor((maxV - minV) / lineSpacing)) + 1);
    result.lineCount = lineCount;

    auto tree = pcl::make_shared<pcl::search::KdTree<pcl::PointXYZRGB>>();
    tree->setInputCloud(working);

    std::vector<Pose6d> pathPoses;
    pathPoses.reserve(static_cast<std::size_t>(lineCount) * 32u);

    for (int line = 0; line < lineCount; ++line)
    {
        const float v = minV + static_cast<float>(line) * static_cast<float>(lineSpacing);
        std::vector<Pose6d> row;
        for (double u = minU; u <= maxU + 1e-9; u += pointSpacing)
        {
            const Eigen::Vector3f probe =
                origin + static_cast<float>(u) * axisU + v * axisV;
            pcl::PointXYZRGB query;
            query.x = probe.x();
            query.y = probe.y();
            query.z = probe.z();

            std::vector<int> indices(1);
            std::vector<float> distances(1);
            if (tree->nearestKSearch(query, 1, indices, distances) <= 0)
            {
                continue;
            }
            if (distances[0] > static_cast<float>((lineSpacing * lineSpacing) * 4.0))
            {
                continue;
            }

            const auto& hit = working->points[static_cast<std::size_t>(indices[0])];
            Eigen::Vector3f surface(hit.x, hit.y, hit.z);
            Eigen::Vector3f outward = params.flipNormal ? (-axisN) : axisN;
            Eigen::Vector3f toolPos =
                surface + outward * static_cast<float>(params.standoffMeters);
            row.push_back(makeToolPose(toolPos, axisU, axisN, params.flipNormal));
        }

        if (row.empty())
        {
            continue;
        }
        if (params.zigzag && (line % 2 == 1))
        {
            std::reverse(row.begin(), row.end());
        }
        pathPoses.insert(pathPoses.end(), row.begin(), row.end());
    }

    if (pathPoses.empty())
    {
        result.message = QStringLiteral("未能生成有效光栅路径");
        return result;
    }

    if (params.addApproachRetreat && params.approachHeightMeters > 1e-6)
    {
        Eigen::Vector3f outward = params.flipNormal ? (-axisN) : axisN;
        Pose6d approach = pathPoses.front();
        approach.x += outward.x() * params.approachHeightMeters;
        approach.y += outward.y() * params.approachHeightMeters;
        approach.z += outward.z() * params.approachHeightMeters;
        Pose6d retreat = pathPoses.back();
        retreat.x += outward.x() * params.approachHeightMeters;
        retreat.y += outward.y() * params.approachHeightMeters;
        retreat.z += outward.z() * params.approachHeightMeters;
        pathPoses.insert(pathPoses.begin(), approach);
        pathPoses.push_back(retreat);
    }

    result.success = true;
    result.poses = std::move(pathPoses);
    result.message = QStringLiteral("规划成功：%1 条 LIN 位姿，%2 行")
        .arg(static_cast<int>(result.poses.size()))
        .arg(result.lineCount);
    return result;
}
