#include "planning/RobotFeatureSurfaceFitter.h"



#include <pcl/point_types.h>




#include <Eigen/Dense>



#include <algorithm>
#include <cstdint>

#include <cmath>

#include <map>
#include <unordered_map>

#include <utility>

#include <vector>



namespace

{

bool isFiniteXyz(const pcl::PointXYZRGB& point)

{

    return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);

}



double evaluateQuadratic(const std::array<double, 6>& coefficients, double x, double y)

{

    return coefficients[0] * x * x

        + coefficients[1] * x * y

        + coefficients[2] * y * y

        + coefficients[3] * x

        + coefficients[4] * y

        + coefficients[5];

}




struct CellKey
{
    std::int64_t x = 0;
    std::int64_t y = 0;
    std::int64_t z = 0;

    bool operator==(const CellKey& other) const
    {
        return x == other.x && y == other.y && z == other.z;
    }
};

struct CellKeyHash
{
    std::size_t operator()(const CellKey& key) const
    {
        std::size_t hash = static_cast<std::size_t>(key.x) * 73856093u;
        hash ^= static_cast<std::size_t>(key.y) * 19349663u;
        hash ^= static_cast<std::size_t>(key.z) * 83492791u;
        return hash;
    }
};

CellKey cellKeyOf(double x, double y, double z, double cellSize)
{
    return {
        static_cast<std::int64_t>(std::floor(x / cellSize)),
        static_cast<std::int64_t>(std::floor(y / cellSize)),
        static_cast<std::int64_t>(std::floor(z / cellSize))};
}

bool nearAnyFeatureXy(

    const std::vector<Eigen::Vector2d>& featureXy,

    double x,

    double y,

    double radius)

{

    const double radius2 = radius * radius;

    for (const Eigen::Vector2d& point : featureXy)

    {

        const double dx = point.x() - x;

        const double dy = point.y() - y;

        if (dx * dx + dy * dy <= radius2)

        {

            return true;

        }

    }

    return false;

}

} // namespace



RobotFeatureSurfaceFitResult RobotFeatureSurfaceFitter::extract(
    const RobotColoredPointCloud& bodyCloud,
    const RobotColoredPointCloud& featureCloud,
    const RobotFeatureSurfaceFitParams& params)
{
    RobotFeatureSurfaceFitResult result;
    if (featureCloud.pointCount() < 3)
    {
        result.message = QStringLiteral("特征点过少，无法拟合曲面");
        return result;
    }
    if (bodyCloud.empty())
    {
        result.message = QStringLiteral("本体点云为空");
        return result;
    }

    const double radius = std::max(0.1, params.distanceMm);
    const double radius2 = radius * radius;
    constexpr double kFeatureCoincidenceMm = 1.0e-4;
    const double coincidence2 = kFeatureCoincidenceMm * kFeatureCoincidenceMm;

    struct FeatureSample
    {
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
    };

    std::vector<FeatureSample> features;
    features.reserve(static_cast<std::size_t>(featureCloud.pointCount()));
    double minX = 0.0;
    double minY = 0.0;
    double minZ = 0.0;
    double maxX = 0.0;
    double maxY = 0.0;
    double maxZ = 0.0;
    bool hasFeature = false;
    for (const auto& point : featureCloud.cloud.points)
    {
        if (!isFiniteXyz(point))
        {
            continue;
        }
        const FeatureSample sample{point.x, point.y, point.z};
        if (!hasFeature)
        {
            minX = maxX = sample.x;
            minY = maxY = sample.y;
            minZ = maxZ = sample.z;
            hasFeature = true;
        }
        else
        {
            minX = std::min(minX, sample.x);
            maxX = std::max(maxX, sample.x);
            minY = std::min(minY, sample.y);
            maxY = std::max(maxY, sample.y);
            minZ = std::min(minZ, sample.z);
            maxZ = std::max(maxZ, sample.z);
        }
        features.push_back(sample);
    }
    if (features.empty())
    {
        result.message = QStringLiteral("特征点云无有效点");
        return result;
    }

    std::unordered_map<CellKey, std::vector<FeatureSample>, CellKeyHash> grid;
    grid.reserve(features.size());
    for (const FeatureSample& sample : features)
    {
        grid[cellKeyOf(sample.x, sample.y, sample.z, radius)].push_back(sample);
    }

    const double boxMinX = minX - radius;
    const double boxMaxX = maxX + radius;
    const double boxMinY = minY - radius;
    const double boxMaxY = maxY + radius;
    const double boxMinZ = minZ - radius;
    const double boxMaxZ = maxZ + radius;

    std::vector<int> accepted;
    accepted.reserve(std::min(
        static_cast<std::size_t>(bodyCloud.pointCount()),
        features.size() * 32));
    for (int index = 0; index < bodyCloud.pointCount(); ++index)
    {
        const auto& point = bodyCloud.cloud.points[static_cast<std::size_t>(index)];
        if (!isFiniteXyz(point))
        {
            continue;
        }
        if (point.x < boxMinX || point.x > boxMaxX ||
            point.y < boxMinY || point.y > boxMaxY ||
            point.z < boxMinZ || point.z > boxMaxZ)
        {
            continue;
        }

        const CellKey key = cellKeyOf(point.x, point.y, point.z, radius);
        bool coincident = false;
        bool withinRadius = false;
        for (int dz = -1; dz <= 1 && !coincident; ++dz)
        {
            for (int dy = -1; dy <= 1 && !coincident; ++dy)
            {
                for (int dx = -1; dx <= 1 && !coincident; ++dx)
                {
                    const CellKey neighbor{
                        key.x + dx,
                        key.y + dy,
                        key.z + dz};
                    const auto found = grid.find(neighbor);
                    if (found == grid.end())
                    {
                        continue;
                    }
                    for (const FeatureSample& sample : found->second)
                    {
                        const double deltaX = static_cast<double>(point.x) - sample.x;
                        const double deltaY = static_cast<double>(point.y) - sample.y;
                        const double deltaZ = static_cast<double>(point.z) - sample.z;
                        const double distance2 = deltaX * deltaX + deltaY * deltaY + deltaZ * deltaZ;
                        if (distance2 <= coincidence2)
                        {
                            coincident = true;
                            break;
                        }
                        if (distance2 <= radius2)
                        {
                            withinRadius = true;
                        }
                    }
                }
            }
        }
        if (!coincident && withinRadius)
        {
            accepted.push_back(index);
        }
    }

    result.bodyPointCount = static_cast<int>(accepted.size());
    if (result.bodyPointCount < params.minBodyPoints)
    {
        result.message = QStringLiteral("邻域本体点过少（%1，至少 %2）。可增大距离。")
            .arg(result.bodyPointCount)
            .arg(params.minBodyPoints);
        return result;
    }

    result.bodyCloud.reserve(result.bodyPointCount);
    for (int index : accepted)
    {
        const auto& point = bodyCloud.cloud.points[static_cast<std::size_t>(index)];
        result.bodyCloud.addPoint(point.x, point.y, point.z, 255, 255, 0);
    }

    result.success = true;
    result.message = QStringLiteral("已提取黄色本体点 %1").arg(result.bodyPointCount);
    return result;
}

RobotFeatureSurfaceFitResult RobotFeatureSurfaceFitter::fit(

    const RobotColoredPointCloud& bodyCloud,

    const RobotColoredPointCloud& featureCloud,

    const RobotFeatureSurfaceFitParams& params)

{

    RobotFeatureSurfaceFitResult result = extract(bodyCloud, featureCloud, params);

    if (!result.success)

    {

        return result;

    }



    const double radius = std::max(0.1, params.distanceMm);

    Eigen::Vector3d centroid = Eigen::Vector3d::Zero();

    std::vector<Eigen::Vector3d> bodySamples;

    bodySamples.reserve(static_cast<std::size_t>(result.bodyCloud.pointCount()));

    for (const auto& point : result.bodyCloud.cloud.points)

    {

        Eigen::Vector3d sample(point.x, point.y, point.z);

        centroid += sample;

        bodySamples.push_back(sample);

    }

    centroid /= static_cast<double>(bodySamples.size());



    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();

    for (const Eigen::Vector3d& sample : bodySamples)

    {

        const Eigen::Vector3d delta = sample - centroid;

        covariance += delta * delta.transpose();

    }

    covariance /= static_cast<double>(bodySamples.size());



    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigenSolver(covariance);

    if (eigenSolver.info() != Eigen::Success)

    {

        result.message = QStringLiteral("无法估计局部曲面法向");

        return result;

    }



    const Eigen::Vector3d normal = eigenSolver.eigenvectors().col(0).normalized();

    Eigen::Vector3d helper(0.0, 0.0, 1.0);

    if (std::abs(normal.dot(helper)) > 0.9)

    {

        helper = Eigen::Vector3d(1.0, 0.0, 0.0);

    }

    const Eigen::Vector3d axisU = normal.cross(helper).normalized();

    const Eigen::Vector3d axisV = normal.cross(axisU).normalized();

    result.hasFrame = true;

    result.origin = {centroid.x(), centroid.y(), centroid.z()};

    result.axisU = {axisU.x(), axisU.y(), axisU.z()};

    result.axisV = {axisV.x(), axisV.y(), axisV.z()};

    result.axisN = {normal.x(), normal.y(), normal.z()};



    const int sampleCount = static_cast<int>(bodySamples.size());

    Eigen::MatrixXd design(sampleCount, 6);

    Eigen::VectorXd heights(sampleCount);

    for (int index = 0; index < sampleCount; ++index)

    {

        const Eigen::Vector3d delta = bodySamples[static_cast<std::size_t>(index)] - centroid;

        const double x = delta.dot(axisU);

        const double y = delta.dot(axisV);

        design(index, 0) = x * x;

        design(index, 1) = x * y;

        design(index, 2) = y * y;

        design(index, 3) = x;

        design(index, 4) = y;

        design(index, 5) = 1.0;

        heights(index) = delta.dot(normal);

    }



    const Eigen::Matrix<double, 6, 6> normalMatrix = design.transpose() * design;

    const Eigen::Matrix<double, 6, 1> normalVector = design.transpose() * heights;

    Eigen::LDLT<Eigen::Matrix<double, 6, 6>> solver(normalMatrix);

    if (solver.info() != Eigen::Success)

    {

        result.message = QStringLiteral("本体点不足以确定二次曲面（点太少或过于共线）");

        return result;

    }

    const Eigen::Matrix<double, 6, 1> pivot = solver.vectorD();

    for (int index = 0; index < 6; ++index)

    {

        if (!std::isfinite(pivot(index)) || std::abs(pivot(index)) < 1e-12)

        {

            result.message = QStringLiteral("本体点不足以确定二次曲面（点太少或过于共线）");

            return result;

        }

    }



    const Eigen::Matrix<double, 6, 1> solved = solver.solve(normalVector);

    for (int index = 0; index < 6; ++index)

    {

        result.coefficients[static_cast<std::size_t>(index)] = solved(index);

    }



    double residualSum = 0.0;

    for (int index = 0; index < sampleCount; ++index)

    {

        const double predicted = design.row(index).dot(solved);

        const double residual = heights(index) - predicted;

        residualSum += residual * residual;

    }

    result.rmsMm = std::sqrt(residualSum / static_cast<double>(sampleCount));



    std::vector<Eigen::Vector2d> featureXy;

    featureXy.reserve(static_cast<std::size_t>(featureCloud.pointCount()));

    double minX = 0.0;

    double maxX = 0.0;

    double minY = 0.0;

    double maxY = 0.0;

    bool hasFeatureXy = false;

    for (const auto& featurePoint : featureCloud.cloud.points)

    {

        if (!isFiniteXyz(featurePoint))

        {

            continue;

        }

        const Eigen::Vector3d delta(

            featurePoint.x - centroid.x(),

            featurePoint.y - centroid.y(),

            featurePoint.z - centroid.z());

        const Eigen::Vector2d xy(delta.dot(axisU), delta.dot(axisV));

        if (!hasFeatureXy)

        {

            minX = maxX = xy.x();

            minY = maxY = xy.y();

            hasFeatureXy = true;

        }

        else

        {

            minX = std::min(minX, xy.x());

            maxX = std::max(maxX, xy.x());

            minY = std::min(minY, xy.y());

            maxY = std::max(maxY, xy.y());

        }

        featureXy.push_back(xy);

    }

    if (featureXy.empty())

    {

        result.message = QStringLiteral("特征点无有效坐标，无法生成曲面网格");

        return result;

    }



    minX -= radius;

    maxX += radius;

    minY -= radius;

    maxY += radius;

    result.uMin = minX;

    result.uMax = maxX;

    result.vMin = minY;

    result.vMax = maxY;

    const double span = std::max(maxX - minX, maxY - minY);

    double step = std::max(0.1, params.meshStepMm);

    if (span / step > 200.0)

    {

        step = span / 200.0;

    }



    const int countX = std::max(1, static_cast<int>(std::ceil((maxX - minX) / step)));

    const int countY = std::max(1, static_cast<int>(std::ceil((maxY - minY) / step)));



    std::map<std::pair<int, int>, unsigned int> vertexOf;

    auto vertexAt = [&](int gridX, int gridY) -> unsigned int {

        const std::pair<int, int> key(gridX, gridY);

        const auto found = vertexOf.find(key);

        if (found != vertexOf.end())

        {

            return found->second;

        }

        const double x = minX + static_cast<double>(gridX) * step;

        const double y = minY + static_cast<double>(gridY) * step;

        const double z = evaluateQuadratic(result.coefficients, x, y);

        const Eigen::Vector3d world = centroid + axisU * x + axisV * y + normal * z;

        const unsigned int index = static_cast<unsigned int>(result.mesh.vertices.size());

        result.mesh.vertices.push_back({

            static_cast<float>(world.x()),

            static_cast<float>(world.y()),

            static_cast<float>(world.z())});

        vertexOf.emplace(key, index);

        return index;

    };



    for (int gridY = 0; gridY < countY; ++gridY)

    {

        for (int gridX = 0; gridX < countX; ++gridX)

        {

            const double centerX = minX + (static_cast<double>(gridX) + 0.5) * step;

            const double centerY = minY + (static_cast<double>(gridY) + 0.5) * step;

            if (!nearAnyFeatureXy(featureXy, centerX, centerY, radius))

            {

                continue;

            }

            const unsigned int v00 = vertexAt(gridX, gridY);

            const unsigned int v10 = vertexAt(gridX + 1, gridY);

            const unsigned int v11 = vertexAt(gridX + 1, gridY + 1);

            const unsigned int v01 = vertexAt(gridX, gridY + 1);

            result.mesh.triangleIndices.push_back(v00);

            result.mesh.triangleIndices.push_back(v10);

            result.mesh.triangleIndices.push_back(v11);

            result.mesh.triangleIndices.push_back(v00);

            result.mesh.triangleIndices.push_back(v11);

            result.mesh.triangleIndices.push_back(v01);

        }

    }



    if (result.mesh.empty())

    {

        result.message = QStringLiteral("二次曲面已拟合，但网格范围为空");

        return result;

    }



    result.success = true;

    result.message = QStringLiteral("黄色本体点 %1，曲面 RMS %2 mm")

        .arg(result.bodyPointCount)

        .arg(result.rmsMm, 0, 'f', 2);

    return result;

}

