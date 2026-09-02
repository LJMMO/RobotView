#ifndef _ROBOTBACKEND_PAYLOAD_CODEC_H_
#define _ROBOTBACKEND_PAYLOAD_CODEC_H_
#include "RobotExport.h"

#include "msg/RobotMessageEnvelope.h"

#include <QHash>
#include <QJsonObject>
#include <QJsonValue>
#include <QString>
#include <QStringList>
#include <QVariant>

#include <functional>

/// 当前信封结构版本。载荷结构不兼容变更时递增，旧录制文件据此判定可读性�?
constexpr quint16 kRobotMessageSchemaVersion = 1;

// 载荷编解码注册表�?
//
// RobotPropertyPayload 内部是类型擦除的 QVariant，Qt 无法对任意自定义结构做通用
// JSON 序列化，因此录制与跨进程都需要按类型登记编解码器。机制放在这里，具体�?
// 类型目录由能同时看到全部领域类型的层登记（见 RobotView �?RobotPayloadCodecRegistration）�?
class ROBOTMESSAGEBUS_API RobotPayloadCodec
{
public:
    using Encoder = std::function<QJsonValue(const QVariant&)>;
    using Decoder = std::function<QVariant(const QJsonValue&)>;

    static RobotPayloadCodec& instance();

    void registerCodec(int metaTypeId, const QString& typeName, Encoder encoder, Decoder decoder);

    template<typename T>
    void registerCodec(
        const QString& typeName,
        std::function<QJsonValue(const T&)> encoder,
        std::function<T(const QJsonValue&)> decoder)
    {
        registerCodec(
            qMetaTypeId<T>(),
            typeName,
            [encoder](const QVariant& value) { return encoder(value.value<T>()); },
            [decoder](const QJsonValue& json) { return QVariant::fromValue(decoder(json)); });
    }

    bool canEncode(const QVariant& value) const;
    bool encode(const QVariant& value, QString& outTypeName, QJsonValue& outJson) const;
    bool decode(const QString& typeName, const QJsonValue& json, QVariant& outValue) const;

    QStringList registeredTypeNames() const;
    void clear();

private:
    RobotPayloadCodec() = default;

    struct Entry
    {
        QString typeName;
        Encoder encoder;
        Decoder decoder;
    };

    QHash<int, Entry> byMetaType_;
    QHash<QString, Entry> byName_;
};

/// 信封落盘表示。载荷类型未登记编解码器时返�?false，调用方应跳过该条而非中断录制�?
ROBOTMESSAGEBUS_API bool robotMessageEnvelopeToJson(const RobotMessageEnvelope& envelope, QJsonObject& outJson);
ROBOTMESSAGEBUS_API bool robotMessageEnvelopeFromJson(
    const QJsonObject& json,
    RobotMessageEnvelope& outEnvelope,
    QString* errorMessage = nullptr);

#endif
