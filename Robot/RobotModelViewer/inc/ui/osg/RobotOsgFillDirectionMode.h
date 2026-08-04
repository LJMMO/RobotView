#ifndef _ROBOTVIEW_OSG_FILL_DIRECTION_MODE_H_
#define _ROBOTVIEW_OSG_FILL_DIRECTION_MODE_H_
#include "RobotExport.h"

enum class RobotOsgFillDirectionMode
{
    AlongSurfaceNormal = 0,
    AgainstSurfaceNormal,
    WorldPositiveZ,
    WorldNegativeZ,
    WorldPositiveX,
    WorldNegativeX,
    WorldPositiveY,
    WorldNegativeY
};

#endif // _ROBOTVIEW_OSG_FILL_DIRECTION_MODE_H_
