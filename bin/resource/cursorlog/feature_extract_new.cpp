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
