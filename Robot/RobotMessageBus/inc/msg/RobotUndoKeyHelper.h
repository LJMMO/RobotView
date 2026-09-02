#ifndef _ROBOTMESSAGEBUS_UNDO_KEY_HELPER_H_

#define _ROBOTMESSAGEBUS_UNDO_KEY_HELPER_H_

#include "RobotExport.h"



#include "comm/RobotCommTypes.h"

#include "msg/RobotPropertyPayload.h"

#include "simulation/RobotArmFrameSet.h"

#include "ui/RobotPropertyPageIds.h"

#include "ui/properties/RobotSharedPropertyPayloadTypes.h"



#include <QString>



/// 从属性 commit 载荷提取 mergeKey / targetKey（pageId + 业务主键）。

class RobotUndoKeyHelper

{

public:

    static QString mergeKeyForPropertyCommit(

        const RobotPropertyPayload& payload,

        const QString& contextArmId = QString());



    static QString targetKeyForPropertyCommit(

        const RobotPropertyPayload& payload,

        const QString& contextArmId = QString());



    static QString descriptionForPropertyCommit(const RobotPropertyPayload& payload);

};



#endif

