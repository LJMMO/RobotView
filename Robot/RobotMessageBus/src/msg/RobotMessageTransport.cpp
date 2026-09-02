#include "msg/RobotMessageTransport.h"

RobotMessageTransport::RobotMessageTransport(QObject* parent)
    : QObject(parent)
{
}

RobotMessageTransport::~RobotMessageTransport() = default;

RobotMessageLoopbackTransport::RobotMessageLoopbackTransport(QString id, QObject* parent)
    : RobotMessageTransport(parent)
    , id_(std::move(id))
{
}

bool RobotMessageLoopbackTransport::open(QString* errorMessage)
{
    Q_UNUSED(errorMessage);
    open_ = true;
    return true;
}

void RobotMessageLoopbackTransport::close()
{
    open_ = false;
}

bool RobotMessageLoopbackTransport::send(const QJsonObject& envelopeJson)
{
    if (!open_ || !peer_ || !peer_->isOpen())
    {
        return false;
    }
    peer_->deliver(envelopeJson);
    return true;
}

void RobotMessageLoopbackTransport::deliver(const QJsonObject& envelopeJson)
{
    Q_EMIT received(envelopeJson);
}
