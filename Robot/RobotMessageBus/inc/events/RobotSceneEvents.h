#ifndef _ROBOTMESSAGEBUS_SCENE_EVENTS_H_

#define _ROBOTMESSAGEBUS_SCENE_EVENTS_H_

#include "RobotExport.h"



#include "model/RobotWorldFloorGrid.h"



#include <QMetaType>



struct RobotSceneFloorGridUpdatedEvent

{

    RobotWorldFloorGridParams params;

};

Q_DECLARE_METATYPE(RobotSceneFloorGridUpdatedEvent)



/// CAD 模型属性已确认；完整载荷在同 topic 的 RobotPropertyPayload 中。

struct RobotSceneCadModelUpdatedEvent

{

};

Q_DECLARE_METATYPE(RobotSceneCadModelUpdatedEvent)



#endif

