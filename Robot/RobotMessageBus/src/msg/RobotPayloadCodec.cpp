#include "msg/RobotPayloadCodec.h"

namespace
{
    const QString kKeyTopic = QStringLiteral("topic");
    const QString kKeySeq = QStringLiteral("seq");
    const QString kKeyTs = QStringLiteral("tsUtcNs");
    const QString kKeySource = QStringLiteral("source");
    const QString kKeySchema = QStringLiteral("schemaVersion");
    const QString kKeyPageId = QStringLiteral("pageId");
    const QString kKeyPayloadType = QStringLiteral("payloadType");
    const QString kKeyPayload = QStringLiteral("payload");
}

RobotPayloadCodec& RobotPayloadCodec::instance()
{
    static RobotPayloadCodec codec;
    return codec;
}

void RobotPayloadCodec::registerCodec(
    int metaTypeId,
    const QString& typeName,
    Encoder encoder,
    Decoder decoder)
{
    if (metaTypeId == QMetaType::UnknownType || typeName.isEmpty() || !encoder || !decoder)
    {
        return;
    }

    Entry entry;
    entry.typeName = typeName;
    entry.encoder = std::move(encoder);
    entry.decoder = std::move(decoder);
    byMetaType_.insert(metaTypeId, entry);
    byName_.insert(typeName, entry);
}

bool RobotPayloadCodec::canEncode(const QVariant& value) const
{
    return byMetaType_.contains(value.userType());
}

bool RobotPayloadCodec::encode(const QVariant& value, QString& outTypeName, QJsonValue& outJson) const
{
    const auto it = byMetaType_.constFind(value.userType());
    if (it == byMetaType_.constEnd())
    {
        return false;
    }
    outTypeName = it->typeName;
    outJson = it->encoder(value);
    return true;
}

bool RobotPayloadCodec::decode(const QString& typeName, const QJsonValue& json, QVariant& outValue) const
{
    const auto it = byName_.constFind(typeName);
    if (it == byName_.constEnd())
    {
        return false;
    }
    outValue = it->decoder(json);
    return true;
}

QStringList RobotPayloadCodec::registeredTypeNames() const
{
    QStringList names = byName_.keys();
    names.sort();
    return names;
}

void RobotPayloadCodec::clear()
{
    byMetaType_.clear();
    byName_.clear();
}

bool robotMessageEnvelopeToJson(const RobotMessageEnvelope& envelope, QJsonObject& outJson)
{
    QString payloadType;
    QJsonValue payloadJson;
    if (!RobotPayloadCodec::instance().encode(envelope.payload.rawData(), payloadType, payloadJson))
    {
        return false;
    }

    QJsonObject json;
    json.insert(kKeyTopic, envelope.topic);
    // JSON 数字�?double�?3 位以上会丢精度，�?seq 与纳秒时间戳一律存字符串�?
    json.insert(kKeySeq, QString::number(envelope.seq));
    json.insert(kKeyTs, QString::number(envelope.tsUtcNs));
    json.insert(kKeySource, envelope.sourceModuleId);
    json.insert(kKeySchema, static_cast<int>(envelope.schemaVersion));
    json.insert(kKeyPageId, envelope.payload.pageId());
    json.insert(kKeyPayloadType, payloadType);
    json.insert(kKeyPayload, payloadJson);
    outJson = json;
    return true;
}

bool robotMessageEnvelopeFromJson(
    const QJsonObject& json,
    RobotMessageEnvelope& outEnvelope,
    QString* errorMessage)
{
    const auto fail = [errorMessage](const QString& message) {
        if (errorMessage)
        {
            *errorMessage = message;
        }
        return false;
    };

    const QString topic = json.value(kKeyTopic).toString();
    if (topic.isEmpty())
    {
        return fail(QStringLiteral("信封缺少 topic"));
    }

    const int schemaVersion = json.value(kKeySchema).toInt(kRobotMessageSchemaVersion);
    if (schemaVersion > static_cast<int>(kRobotMessageSchemaVersion))
    {
        return fail(QStringLiteral("录制文件�?schemaVersion %1 高于当前支持�?%2")
                        .arg(schemaVersion)
                        .arg(kRobotMessageSchemaVersion));
    }

    const QString payloadType = json.value(kKeyPayloadType).toString();
    QVariant payloadValue;
    if (!RobotPayloadCodec::instance().decode(payloadType, json.value(kKeyPayload), payloadValue))
    {
        return fail(QStringLiteral("payload type %1 has no registered codec").arg(payloadType));
    }

    RobotMessageEnvelope envelope;
    envelope.topic = topic;
    envelope.seq = json.value(kKeySeq).toString().toULongLong();
    envelope.tsUtcNs = json.value(kKeyTs).toString().toLongLong();
    envelope.sourceModuleId = json.value(kKeySource).toString();
    envelope.schemaVersion = static_cast<quint16>(schemaVersion);
    envelope.payload = RobotPropertyPayload::fromRaw(json.value(kKeyPageId).toString(), payloadValue);
    outEnvelope = envelope;
    return true;
}
