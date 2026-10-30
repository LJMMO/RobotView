#include "app/RobotMessageStationBundle.h"

#include "app/RobotDocumentContext.h"

void wireDocumentStation(RobotDocumentContext& context, RobotMessageStationBundle& bundle)
{
    bundle.setupTransport(context, context.documentId());
    bundle.setupStation(context);
}
