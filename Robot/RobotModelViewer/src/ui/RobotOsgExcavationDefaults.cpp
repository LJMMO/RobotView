#include "ui/RobotOsgExcavationDefaults.h"

#include <algorithm>
#include <cmath>

double robotOsgExcavationReferenceExtent(const RobotOsgModelInfo& info)
{
    const double dx = std::abs(info.boundsMaxX - info.boundsMinX);
    const double dy = std::abs(info.boundsMaxY - info.boundsMinY);
    const double dz = std::abs(info.boundsMaxZ - info.boundsMinZ);
    return std::max({dx, dy, dz, 1.0});
}

double robotOsgExcavationDefaultRadius(const RobotOsgModelInfo& info)
{
    return robotOsgExcavationReferenceExtent(info) * 0.05;
}

double robotOsgExcavationDefaultDepth(const RobotOsgModelInfo& info)
{
    return robotOsgExcavationReferenceExtent(info) * 0.08;
}

double robotOsgExcavationDefaultBoxWidth(const RobotOsgModelInfo& info)
{
    return robotOsgExcavationReferenceExtent(info) * 0.10;
}
