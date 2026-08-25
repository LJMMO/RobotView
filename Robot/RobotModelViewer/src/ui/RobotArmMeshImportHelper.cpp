#include "ui/RobotArmMeshImportHelper.h"

#include "device/RobotArmDevice.h"
#include "io/RobotOcctMeshCache.h"
#include "io/RobotUrdfMeshScale.h"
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
        if (!RobotUrdfMeshScale::isDefaultMeshScale(visual.meshScale))
        {
            return;
        }

        const std::string meshPath = visual.meshPath.toLocal8Bit().constData();
        const double maxAbs = RobotOcctMeshCache::maxAbsCoordinateForPath(meshPath);
        if (maxAbs > 10.0)
        {
            visual.meshScale = {
                RobotUrdfMeshScale::kMillimeterToUrdfMeter,
                RobotUrdfMeshScale::kMillimeterToUrdfMeter,
                RobotUrdfMeshScale::kMillimeterToUrdfMeter};
        }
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
