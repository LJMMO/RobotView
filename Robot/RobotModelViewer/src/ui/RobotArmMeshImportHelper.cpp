#include "ui/RobotArmMeshImportHelper.h"

#include "device/RobotArmDevice.h"
#include "io/RobotOcctMeshCache.h"
#include "model/RobotArmLinkVisual.h"

#include <QHash>
#include <QSet>
#include <QString>

#include <string>
#include <vector>

namespace
{
    void collectMeshPaths(const RobotArmLinkVisual& visual, QSet<QString>& paths)
    {
        if (visual.hasMesh && !visual.meshPath.isEmpty())
        {
            paths.insert(visual.meshPath);
        }
    }

    void applyDeferredMeshScale(RobotArmLinkVisual& visual)
    {
        if (!visual.hasMesh || visual.meshPath.isEmpty())
        {
            return;
        }
        if (visual.meshScaleSpecified)
        {
            return;
        }

        const std::string meshPath = visual.meshPath.toLocal8Bit().constData();
        const double maxAbs = RobotOcctMeshCache::maxAbsCoordinateForPath(meshPath);
        visual.meshScale = maxAbs > 10.0
            ? std::array<double, 3>{1.0, 1.0, 1.0}
            : std::array<double, 3>{1000.0, 1000.0, 1000.0};
        visual.meshScaleSpecified = true;
    }
}

void prepareArmMeshesForDisplay(RobotArmDevice& arm)
{
    QSet<QString> uniquePaths;
    collectMeshPaths(arm.baseLinkVisual(), uniquePaths);
    for (const RobotArmLinkVisual& visual : arm.linkVisuals())
    {
        collectMeshPaths(visual, uniquePaths);
    }
    for (const RobotArmLinkVisual& visual : arm.urdfLinkVisuals())
    {
        collectMeshPaths(visual, uniquePaths);
    }

    std::vector<std::string> meshPaths;
    meshPaths.reserve(static_cast<size_t>(uniquePaths.size()));
    for (const QString& path : uniquePaths)
    {
        meshPaths.push_back(path.toLocal8Bit().constData());
    }
    if (!meshPaths.empty())
    {
        RobotOcctMeshCache::warmPaths(meshPaths);
    }

    RobotArmLinkVisual baseVisual = arm.baseLinkVisual();
    applyDeferredMeshScale(baseVisual);
    arm.setBaseLinkVisual(baseVisual);

    std::vector<RobotArmLinkVisual> linkVisuals = arm.linkVisuals();
    for (RobotArmLinkVisual& visual : linkVisuals)
    {
        applyDeferredMeshScale(visual);
    }
    arm.setLinkVisuals(linkVisuals);

    QHash<QString, RobotArmLinkVisual> urdfLinkVisuals = arm.urdfLinkVisuals();
    for (auto it = urdfLinkVisuals.begin(); it != urdfLinkVisuals.end(); ++it)
    {
        applyDeferredMeshScale(it.value());
    }
    arm.setUrdfSceneLinks(arm.urdfRootLinkName(), urdfLinkVisuals);
}
