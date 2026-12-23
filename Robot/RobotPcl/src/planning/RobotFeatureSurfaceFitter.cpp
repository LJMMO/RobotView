#include "planning/RobotFeatureSurfaceFitter.h"

#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <Eigen/Dense>



#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <numeric>
#include <set>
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

double medianOf(std::vector<double> values)
{
    if (values.empty())
    {
        return 0.0;
    }
    const std::size_t mid = values.size() / 2;
    std::nth_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(mid), values.end());
    if (values.size() % 2 == 1)
    {
        return values[mid];
    }
    const double upper = values[mid];
    std::nth_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(mid) - 1, values.begin() + static_cast<std::ptrdiff_t>(mid));
    return 0.5 * (upper + values[mid - 1]);
}


struct SurfaceFrame
{
    Eigen::Vector3d origin = Eigen::Vector3d::Zero();
    Eigen::Vector3d axisU = Eigen::Vector3d::UnitX();
    Eigen::Vector3d axisV = Eigen::Vector3d::UnitY();
    Eigen::Vector3d axisN = Eigen::Vector3d::UnitZ();
};

bool buildSurfaceFrame(const std::vector<Eigen::Vector3d>& points, SurfaceFrame& frame, QString& errorMessage)
{
    if (points.size() < 3)
    {
        errorMessage = QStringLiteral("本体点过少，无法建立曲面坐标");
        return false;
    }

    Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
    for (const Eigen::Vector3d& point : points)
    {
        centroid += point;
    }
    centroid /= static_cast<double>(points.size());

    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
    for (const Eigen::Vector3d& point : points)
    {
        const Eigen::Vector3d delta = point - centroid;
        covariance += delta * delta.transpose();
    }
    covariance /= static_cast<double>(points.size());

    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigenSolver(covariance);
    if (eigenSolver.info() != Eigen::Success)
    {
        errorMessage = QStringLiteral("无法估计局部曲面法向");
        return false;
    }

    const Eigen::Vector3d normal = eigenSolver.eigenvectors().col(0).normalized();
    Eigen::Vector3d helper(0.0, 0.0, 1.0);
    if (std::abs(normal.dot(helper)) > 0.9)
    {
        helper = Eigen::Vector3d(1.0, 0.0, 0.0);
    }
    frame.origin = centroid;
    frame.axisN = normal;
    frame.axisU = normal.cross(helper).normalized();
    frame.axisV = normal.cross(frame.axisU).normalized();
    return true;
}

bool solveQuadratic(
    const std::vector<Eigen::Vector3d>& points,
    const SurfaceFrame& frame,
    std::array<double, 6>& coefficients,
    double& rmsMm,
    QString& errorMessage)
{
    const int sampleCount = static_cast<int>(points.size());
    if (sampleCount < 6)
    {
        errorMessage = QStringLiteral("本体点不足以确定二次曲面（不能退回平面）");
        return false;
    }

    Eigen::MatrixXd design(sampleCount, 6);
    Eigen::VectorXd heights(sampleCount);
    for (int index = 0; index < sampleCount; ++index)
    {
        const Eigen::Vector3d delta = points[static_cast<std::size_t>(index)] - frame.origin;
        const double x = delta.dot(frame.axisU);
        const double y = delta.dot(frame.axisV);
        design(index, 0) = x * x;
        design(index, 1) = x * y;
        design(index, 2) = y * y;
        design(index, 3) = x;
        design(index, 4) = y;
        design(index, 5) = 1.0;
        heights(index) = delta.dot(frame.axisN);
    }

    const Eigen::Matrix<double, 6, 6> normalMatrix = design.transpose() * design;
    const Eigen::Matrix<double, 6, 1> normalVector = design.transpose() * heights;
    Eigen::LDLT<Eigen::Matrix<double, 6, 6>> solver(normalMatrix);
    if (solver.info() != Eigen::Success)
    {
        errorMessage = QStringLiteral("本体点不足以确定二次曲面（不能退回平面）");
        return false;
    }
    const Eigen::Matrix<double, 6, 1> pivot = solver.vectorD();
    for (int index = 0; index < 6; ++index)
    {
        if (!std::isfinite(pivot(index)) || std::abs(pivot(index)) < 1e-12)
        {
            errorMessage = QStringLiteral("本体点不足以确定二次曲面（不能退回平面）");
            return false;
        }
    }

    const Eigen::Matrix<double, 6, 1> solved = solver.solve(normalVector);
    if (!solved.allFinite())
    {
        errorMessage = QStringLiteral("二次曲面系数无效");
        return false;
    }
    for (int index = 0; index < 6; ++index)
    {
        coefficients[static_cast<std::size_t>(index)] = solved(index);
    }

    double residualSum = 0.0;
    for (int index = 0; index < sampleCount; ++index)
    {
        const double residual = heights(index) - design.row(index).dot(solved);
        residualSum += residual * residual;
    }
    rmsMm = std::sqrt(residualSum / static_cast<double>(sampleCount));
    return true;
}

void orientFrameTowardCamera(SurfaceFrame& frame)
{
    const Eigen::Vector3d towardCamera = -frame.origin;
    if (towardCamera.squaredNorm() < 1.0e-6)
    {
        return;
    }
    if (frame.axisN.dot(towardCamera) < 0.0)
    {
        frame.axisN = -frame.axisN;
        frame.axisU = -frame.axisU;
    }
}

bool buildHeightFieldMesh(
    const std::vector<Eigen::Vector3d>& points,
    const RobotFeatureSurfaceFitParams& params,
    RobotFeatureSurfaceMesh& mesh,
    int& removedFlying,
    QString& errorMessage)
{
    mesh = RobotFeatureSurfaceMesh();
    removedFlying = 0;
    if (points.size() < 3)
    {
        errorMessage = QStringLiteral("无法从本体点生成三角网格");
        return false;
    }

    QString frameError;
    SurfaceFrame frame;
    if (!buildSurfaceFrame(points, frame, frameError))
    {
        errorMessage = frameError;
        return false;
    }
    orientFrameTowardCamera(frame);

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    cloud->reserve(points.size());
    for (const Eigen::Vector3d& point : points)
    {
        cloud->push_back(pcl::PointXYZ(
            static_cast<float>(point.x()),
            static_cast<float>(point.y()),
            static_cast<float>(point.z())));
    }
    pcl::KdTreeFLANN<pcl::PointXYZ> tree;
    tree.setInputCloud(cloud);
    std::vector<double> nearestDistances;
    nearestDistances.reserve(points.size());
    for (int index = 0; index < static_cast<int>(points.size()); ++index)
    {
        std::vector<int> indices(2);
        std::vector<float> squared(2);
        if (tree.nearestKSearch(cloud->at(index), 2, indices, squared) >= 2)
        {
            nearestDistances.push_back(std::sqrt(static_cast<double>(squared[1])));
        }
    }
    if (nearestDistances.empty())
    {
        errorMessage = QStringLiteral("无法从本体点生成三角网格");
        return false;
    }
    const double spacing = std::max(0.05, medianOf(nearestDistances));
    const double cellSize = std::max(
        spacing * 1.2,
        std::min(std::max(0.3, params.meshStepMm), spacing * 2.5));

    struct ProjectedPoint
    {
        double u = 0.0;
        double v = 0.0;
        double height = 0.0;
        int index = -1;
    };
    std::map<std::pair<int, int>, std::vector<ProjectedPoint>> cells;
    for (int index = 0; index < static_cast<int>(points.size()); ++index)
    {
        const Eigen::Vector3d delta = points[static_cast<std::size_t>(index)] - frame.origin;
        ProjectedPoint projected;
        projected.u = delta.dot(frame.axisU);
        projected.v = delta.dot(frame.axisV);
        projected.height = delta.dot(frame.axisN);
        projected.index = index;
        const std::pair<int, int> key(
            static_cast<int>(std::floor(projected.u / cellSize)),
            static_cast<int>(std::floor(projected.v / cellSize)));
        cells[key].push_back(projected);
    }

    struct CellRep
    {
        std::pair<int, int> key;
        Eigen::Vector3d point = Eigen::Vector3d::Zero();
    };
    std::map<std::pair<int, int>, CellRep> representatives;
    for (auto& entry : cells)
    {
        std::vector<double> heights;
        heights.reserve(entry.second.size());
        for (const ProjectedPoint& projected : entry.second)
        {
            heights.push_back(projected.height);
        }
        const double center = medianOf(heights);
        std::vector<double> deviations;
        deviations.reserve(heights.size());
        for (double height : heights)
        {
            deviations.push_back(std::abs(height - center));
        }
        const double threshold = std::max(params.maxResidualMm, 3.0 * 1.4826 * medianOf(deviations));

        const ProjectedPoint* best = &entry.second.front();
        double bestDistance = std::abs(best->height - center);
        for (const ProjectedPoint& projected : entry.second)
        {
            const double distance = std::abs(projected.height - center);
            if (distance < bestDistance)
            {
                best = &projected;
                bestDistance = distance;
            }
            if (distance > threshold)
            {
                ++removedFlying;
            }
        }
        if (bestDistance > threshold)
        {
            --removedFlying;
        }

        CellRep rep;
        rep.key = entry.first;
        rep.point = points[static_cast<std::size_t>(best->index)];
        representatives.emplace(entry.first, rep);
    }

    std::map<std::pair<int, int>, int> component;
    int componentCount = 0;
    std::vector<int> componentSize;
    const int offsets[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
    for (const auto& entry : representatives)
    {
        if (component.find(entry.first) != component.end())
        {
            continue;
        }
        std::vector<std::pair<int, int>> stack;
        stack.push_back(entry.first);
        component.emplace(entry.first, componentCount);
        int size = 0;
        while (!stack.empty())
        {
            const std::pair<int, int> current = stack.back();
            stack.pop_back();
            ++size;
            for (const auto& offset : offsets)
            {
                const std::pair<int, int> neighbor(current.first + offset[0], current.second + offset[1]);
                if (representatives.find(neighbor) == representatives.end() ||
                    component.find(neighbor) != component.end())
                {
                    continue;
                }
                component.emplace(neighbor, componentCount);
                stack.push_back(neighbor);
            }
        }
        componentSize.push_back(size);
        ++componentCount;
    }
    if (componentSize.empty())
    {
        errorMessage = QStringLiteral("无法从本体点生成三角网格");
        return false;
    }
    const int largestComponent = static_cast<int>(std::max_element(componentSize.begin(), componentSize.end()) - componentSize.begin());

    std::map<std::pair<int, int>, int> vertexOf;
    for (const auto& entry : representatives)
    {
        const auto found = component.find(entry.first);
        if (found == component.end() || found->second != largestComponent)
        {
            continue;
        }
        const int vertexIndex = static_cast<int>(mesh.vertices.size());
        vertexOf.emplace(entry.first, vertexIndex);
        mesh.vertices.push_back({
            static_cast<float>(entry.second.point.x()),
            static_cast<float>(entry.second.point.y()),
            static_cast<float>(entry.second.point.z())});
    }

    const double maxEdge = cellSize * 3.0;
    auto edgeShort = [&](const std::pair<int, int>& from, const std::pair<int, int>& to) {
        return (representatives.at(from).point - representatives.at(to).point).norm() <= maxEdge;
    };
    auto addTriangle = [&](const std::pair<int, int>& a, const std::pair<int, int>& b, const std::pair<int, int>& c) {
        mesh.triangleIndices.push_back(static_cast<unsigned int>(vertexOf.at(a)));
        mesh.triangleIndices.push_back(static_cast<unsigned int>(vertexOf.at(b)));
        mesh.triangleIndices.push_back(static_cast<unsigned int>(vertexOf.at(c)));
    };
    for (const auto& entry : vertexOf)
    {
        const std::pair<int, int> cell = entry.first;
        const std::pair<int, int> right(cell.first + 1, cell.second);
        const std::pair<int, int> up(cell.first, cell.second + 1);
        const std::pair<int, int> upRight(cell.first + 1, cell.second + 1);
        if (vertexOf.find(right) == vertexOf.end() ||
            vertexOf.find(up) == vertexOf.end() ||
            vertexOf.find(upRight) == vertexOf.end())
        {
            continue;
        }
        if (!edgeShort(cell, right) || !edgeShort(right, upRight) || !edgeShort(upRight, up) || !edgeShort(up, cell))
        {
            continue;
        }
        if (edgeShort(cell, upRight))
        {
            addTriangle(cell, right, upRight);
            addTriangle(cell, upRight, up);
        }
    }

    if (mesh.empty())
    {
        errorMessage = QStringLiteral("无法从本体点生成三角网格");
        return false;
    }
    return true;
}

void assignFrame(RobotFeatureSurfaceFitResult& result, const SurfaceFrame& frame)
{
    result.hasFrame = true;
    result.origin = {frame.origin.x(), frame.origin.y(), frame.origin.z()};
    result.axisU = {frame.axisU.x(), frame.axisU.y(), frame.axisU.z()};
    result.axisV = {frame.axisV.x(), frame.axisV.y(), frame.axisV.z()};
    result.axisN = {frame.axisN.x(), frame.axisN.y(), frame.axisN.z()};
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

    std::vector<Eigen::Vector3d> points;
    points.reserve(static_cast<std::size_t>(result.bodyCloud.pointCount()));
    for (const auto& point : result.bodyCloud.cloud.points)
    {
        points.emplace_back(point.x, point.y, point.z);
    }

    QString meshError;
    int removedFlying = 0;
    if (!buildHeightFieldMesh(points, params, result.mesh, removedFlying, meshError))
    {
        result.success = false;
        result.hasFrame = false;
        result.removedFlyingPointCount = removedFlying;
        result.message = meshError;
        return result;
    }
    result.removedFlyingPointCount = removedFlying;
    if (static_cast<int>(result.mesh.vertices.size()) < 6)
    {
        result.success = false;
        result.hasFrame = false;
        result.message = QStringLiteral("去除飞点后可用于拟合的格点过少（%1，至少 6），不能退回平面")
            .arg(static_cast<int>(result.mesh.vertices.size()));
        return result;
    }

    std::vector<Eigen::Vector3d> vertices;
    vertices.reserve(result.mesh.vertices.size());
    for (const std::array<float, 3>& vertex : result.mesh.vertices)
    {
        vertices.emplace_back(vertex[0], vertex[1], vertex[2]);
    }
    std::vector<char> alive(vertices.size(), 1);
    const int residualRounds = std::max(0, params.maxResidualIterations);
    int removedResidual = 0;
    SurfaceFrame frame;
    bool fitted = false;
    for (int iteration = 0; iteration <= residualRounds; ++iteration)
    {
        std::vector<Eigen::Vector3d> samples;
        std::vector<std::size_t> sampleIds;
        samples.reserve(vertices.size());
        for (std::size_t index = 0; index < vertices.size(); ++index)
        {
            if (!alive[index])
            {
                continue;
            }
            sampleIds.push_back(index);
            samples.push_back(vertices[index]);
        }
        if (static_cast<int>(samples.size()) < 6)
        {
            result.success = false;
            result.hasFrame = false;
            result.removedResidualPointCount = removedResidual;
            result.message = QStringLiteral("去除大残差点后本体点过少（%1，至少 6），不能退回平面")
                .arg(static_cast<int>(samples.size()));
            return result;
        }

        QString solveError;
        std::array<double, 6> coefficients{};
        double rmsMm = 0.0;
        if (!buildSurfaceFrame(samples, frame, solveError))
        {
            result.success = false;
            result.hasFrame = false;
            result.removedResidualPointCount = removedResidual;
            result.message = solveError;
            return result;
        }
        orientFrameTowardCamera(frame);
        if (!solveQuadratic(samples, frame, coefficients, rmsMm, solveError))
        {
            result.success = false;
            result.hasFrame = false;
            result.removedResidualPointCount = removedResidual;
            result.message = solveError;
            return result;
        }

        result.coefficients = coefficients;
        result.rmsMm = rmsMm;
        assignFrame(result, frame);
        fitted = true;

        if (iteration == residualRounds)
        {
            break;
        }

        std::vector<double> residuals(samples.size(), 0.0);
        std::vector<double> deviations(samples.size(), 0.0);
        for (std::size_t index = 0; index < samples.size(); ++index)
        {
            const Eigen::Vector3d delta = samples[index] - frame.origin;
            const double x = delta.dot(frame.axisU);
            const double y = delta.dot(frame.axisV);
            residuals[index] = delta.dot(frame.axisN) - evaluateQuadratic(coefficients, x, y);
        }
        const double center = medianOf(residuals);
        for (std::size_t index = 0; index < residuals.size(); ++index)
        {
            deviations[index] = std::abs(residuals[index] - center);
        }
        const double mad = medianOf(deviations);
        const double threshold = std::max(params.maxResidualMm, 3.0 * 1.4826 * mad);

        int pending = 0;
        for (std::size_t index = 0; index < residuals.size(); ++index)
        {
            if (std::abs(residuals[index]) > threshold)
            {
                ++pending;
            }
        }
        if (pending == 0)
        {
            break;
        }
        if (pending * 10 > static_cast<int>(samples.size()) * 3)
        {
            result.success = false;
            result.hasFrame = false;
            result.removedResidualPointCount = removedResidual;
            result.message = QStringLiteral("大残差点过多（%1 / %2），这块表面不是一张二次曲面，不能删成平面")
                .arg(pending)
                .arg(static_cast<int>(samples.size()));
            return result;
        }
        for (std::size_t index = 0; index < residuals.size(); ++index)
        {
            if (std::abs(residuals[index]) > threshold)
            {
                alive[sampleIds[index]] = 0;
                ++removedResidual;
            }
        }
    }
    result.removedResidualPointCount = removedResidual;
    if (!fitted)
    {
        result.success = false;
        result.message = QStringLiteral("二次曲面拟合失败");
        return result;
    }

    std::vector<int> remap(vertices.size(), -1);
    std::vector<Eigen::Vector3d> kept;
    kept.reserve(vertices.size());
    for (std::size_t index = 0; index < vertices.size(); ++index)
    {
        if (!alive[index])
        {
            continue;
        }
        remap[index] = static_cast<int>(kept.size());
        kept.push_back(vertices[index]);
    }

    RobotFeatureSurfaceMesh filtered;
    filtered.vertices.reserve(kept.size());
    for (const Eigen::Vector3d& point : kept)
    {
        filtered.vertices.push_back({
            static_cast<float>(point.x()),
            static_cast<float>(point.y()),
            static_cast<float>(point.z())});
    }
    for (std::size_t index = 0; index + 2 < result.mesh.triangleIndices.size(); index += 3)
    {
        const int a = remap[result.mesh.triangleIndices[index]];
        const int b = remap[result.mesh.triangleIndices[index + 1]];
        const int c = remap[result.mesh.triangleIndices[index + 2]];
        if (a < 0 || b < 0 || c < 0)
        {
            continue;
        }
        filtered.triangleIndices.push_back(static_cast<unsigned int>(a));
        filtered.triangleIndices.push_back(static_cast<unsigned int>(b));
        filtered.triangleIndices.push_back(static_cast<unsigned int>(c));
    }
    if (filtered.empty())
    {
        result.success = false;
        result.hasFrame = false;
        result.message = QStringLiteral("去除大残差点后三角网格为空，不能退回平面");
        return result;
    }
    result.mesh = std::move(filtered);

    double minX = 0.0;
    double maxX = 0.0;
    double minY = 0.0;
    double maxY = 0.0;
    for (std::size_t index = 0; index < kept.size(); ++index)
    {
        const Eigen::Vector3d delta = kept[index] - frame.origin;
        const double x = delta.dot(frame.axisU);
        const double y = delta.dot(frame.axisV);
        if (index == 0)
        {
            minX = maxX = x;
            minY = maxY = y;
        }
        else
        {
            minX = std::min(minX, x);
            maxX = std::max(maxX, x);
            minY = std::min(minY, y);
            maxY = std::max(maxY, y);
        }
    }
    const double padding = std::max(0.1, params.meshStepMm);
    result.uMin = minX - padding;
    result.uMax = maxX + padding;
    result.vMin = minY - padding;
    result.vMax = maxY + padding;
    if (!(result.uMax > result.uMin) || !(result.vMax > result.vMin))
    {
        result.success = false;
        result.hasFrame = false;
        result.message = QStringLiteral("曲面参数范围过小");
        return result;
    }

    result.bodyCloud.clear();
    result.bodyCloud.reserve(static_cast<int>(kept.size()));
    for (const Eigen::Vector3d& point : kept)
    {
        result.bodyCloud.addPoint(
            static_cast<float>(point.x()),
            static_cast<float>(point.y()),
            static_cast<float>(point.z()),
            255,
            255,
            0);
    }
    result.bodyPointCount = static_cast<int>(kept.size());
    result.success = true;
    result.message = QStringLiteral("三角网格 %1 顶点 / %2 面，去除飞点 %3、残差点 %4，曲面 RMS %5 mm")
        .arg(result.bodyPointCount)
        .arg(static_cast<int>(result.mesh.triangleIndices.size() / 3))
        .arg(result.removedFlyingPointCount)
        .arg(result.removedResidualPointCount)
        .arg(result.rmsMm, 0, 'f', 2);
    return result;
}

