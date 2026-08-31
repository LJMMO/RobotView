#include "app/RobotPropertyRouter.h"

RobotPropertyRouter::RobotPropertyRouter(QObject* parent)
    : QObject(parent)
{
}

void RobotPropertyRouter::dispatchCommitted(const RobotPropertyPayload& payload)
{
    const auto it = committedHandlers_.constFind(payload.pageId());
    if (it != committedHandlers_.constEnd())
    {
        it.value()(payload);
    }
}

void RobotPropertyRouter::dispatchPreview(const RobotPropertyPayload& payload)
{
    const auto it = previewHandlers_.constFind(payload.pageId());
    if (it != previewHandlers_.constEnd())
    {
        it.value()(payload);
    }
}
