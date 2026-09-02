#ifndef _ROBOTAPPLICATIONSERVICES_SCENE_SERVICE_H_
#define _ROBOTAPPLICATIONSERVICES_SCENE_SERVICE_H_
#include "RobotExport.h"

#include "model/RobotWorldFloorGrid.h"

#include "ui/properties/RobotSharedPropertyPayloadTypes.h"

class RobotPropertyPayload;
class RobotServiceContext;

class ROBOTAPPLICATIONSERVICES_API RobotSceneService
{
public:
    bool commitFloorGrid(const RobotWorldFloorGridParams& params, RobotServiceContext& context);
    bool commitCadModel(const RobotPropertyPayload& payload, RobotServiceContext& context);
    bool commitPoseWaypointProps(const RobotPoseWaypointData& data, RobotServiceContext& context);
};

#endif
