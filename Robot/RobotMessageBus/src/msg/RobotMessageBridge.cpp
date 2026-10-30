#include "msg/RobotMessageBridge.h"

#include "msg/RobotMessageTransport.h"
#include "msg/RobotPayloadCodec.h"
#include "msg/RobotUndoTypes.h"

QString robotMessageRemoteSourcePrefix()
{
    return QStringLiteral("remote:");
}

RobotMessageBridge::RobotMessageBridge(QObject* parent)
    : QObject(parent)
    , whitelist_(defaultTopicWhitelist())
{
}

RobotMessageBridge::~RobotMessageBridge()
{
    detach();
}

QStringList RobotMessageBridge::defaultTopicWhitelist()
{
    return {
        QStringLiteral("property/select/#"),
        QStringLiteral("property/commit/#"),
        QStringLiteral("device/arm/#"),
        QStringLiteral("scene/poseWaypoint/#"),
        QStringLiteral("scene/selection/#"),
        QStringLiteral("program/#"),
        QStringLiteral("data/#")};
}

void RobotMessageBridge::setTopicWhitelist(const QStringList& patterns)
{
    whitelist_ = patterns;
}

bool RobotMessageBridge::acceptsTopic(const QString& topic) const
{
    for (const QString& pattern : whitelist_)
    {
        if (RobotMessageBus::topicMatches(pattern, topic))
        {
            return true;
        }
    }
    return false;
}

bool RobotMessageBridge::attach(
    RobotMessageBus* bus,
    RobotMessageTransport* transport,
    QString* errorMessage)
{
    const auto fail = [errorMessage](const QString& message) {
        if (errorMessage)
        {
            *errorMessage = message;
        }
        return false;
    };

    if (!bus || !transport)
    {
        return fail(QStringLiteral("bus or transport is null"));
    }

    detach();

    if (!transport->isOpen() && !transport->open(errorMessage))
    {
        return false;
    }

    bus_ = bus;
    transport_ = transport;
    sentCount_ = 0;
    receivedCount_ = 0;
    unencodableCount_ = 0;
    undecodableCount_ = 0;

    connect(
        transport_,
        &RobotMessageTransport::received,
        this,
        &RobotMessageBridge::onTransportMessage,
        Qt::UniqueConnection);
    connect(
        transport_,
        &RobotMessageTransport::transportError,
        this,
        &RobotMessageBridge::bridgeError,
        Qt::UniqueConnection);
    // 出站消息挂在总线旁路上，不侵入任何发布方。
    connect(
        bus_,
        &RobotMessageBus::messagePublished,
        this,
        &RobotMessageBridge::onBusMessage,
        Qt::UniqueConnection);
    return true;
}

void RobotMessageBridge::detach()
{
    if (bus_)
    {
        disconnect(bus_, &RobotMessageBus::messagePublished, this, &RobotMessageBridge::onBusMessage);
        bus_ = nullptr;
    }
    if (transport_)
    {
        disconnect(transport_, &RobotMessageTransport::received, this, &RobotMessageBridge::onTransportMessage);
        disconnect(transport_, &RobotMessageTransport::transportError, this, &RobotMessageBridge::bridgeError);
        transport_ = nullptr;
    }
}

void RobotMessageBridge::onBusMessage(const RobotMessageEnvelope& envelope)
{
    if (!transport_)
    {
        return;
    }
    // 远端来的消息不再送回，否则两端会互相转发同一条消息。
    if (envelope.sourceModuleId.startsWith(robotMessageRemoteSourcePrefix()))
    {
        return;
    }
    // 撤销/重做注入的消息不外发，避免跨进程回环。
    if (robotIsUndoRedoSource(envelope.sourceModuleId))
    {
        return;
    }
    if (!acceptsTopic(envelope.topic))
    {
        return;
    }

    QJsonObject json;
    if (!robotMessageEnvelopeToJson(envelope, json))
    {
        ++unencodableCount_;
        return;
    }
    if (transport_->send(json))
    {
        ++sentCount_;
    }
}

void RobotMessageBridge::onTransportMessage(const QJsonObject& envelopeJson)
{
    if (!bus_)
    {
        return;
    }

    RobotMessageEnvelope envelope;
    QString errorMessage;
    if (!robotMessageEnvelopeFromJson(envelopeJson, envelope, &errorMessage))
    {
        ++undecodableCount_;
        Q_EMIT bridgeError(errorMessage);
        return;
    }

    envelope.sourceModuleId = robotMessageRemoteSourcePrefix() + envelope.sourceModuleId;
    // seq 与时间戳由本地总线重新分配，远端的编号在本进程内没有意义。
    envelope.tsUtcNs = 0;
    bus_->publish(envelope);
    ++receivedCount_;
}
