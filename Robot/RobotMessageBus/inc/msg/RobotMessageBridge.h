#ifndef _ROBOTBACKEND_MESSAGE_BRIDGE_H_
#define _ROBOTBACKEND_MESSAGE_BRIDGE_H_
#include "RobotExport.h"

#include "msg/RobotMessageBus.h"

#include <QJsonObject>
#include <QObject>
#include <QString>
#include <QStringList>

class RobotMessageTransport;

/// 从远端收到的消息在本地重新发布时带上的来源前缀。桥接器据此不再把它送回网络�?
/// 否则两端会互相转发同一条消息形成风暴�?
ROBOTMESSAGEBUS_API QString robotMessageRemoteSourcePrefix();

// 把一条总线接到一个传输实现上�?
//
// 出向：订阅总线白名单内�?topic，用 RobotPayloadCodec 序列化后交给传输层�?
// 入向：把传输层收到的信封反序列化，改写来源为「remote:<原来�?」后发布到本地总线�?
//
// 于是同一份业务代码在单进程与多进程下形状一致：模块只认 topic，不知道对端在哪�?
class ROBOTMESSAGEBUS_API RobotMessageBridge : public QObject
{
    Q_OBJECT

public:
    explicit RobotMessageBridge(QObject* parent = nullptr);
    ~RobotMessageBridge() override;

    /// 出向白名单，语法�?RobotMessageBus::topicMatches。默认与录制白名单一致：
    /// 都是「可序列化且值得跨边界」的那批 topic，C 层渲染与输入永不外发�?
    void setTopicWhitelist(const QStringList& patterns);
    QStringList topicWhitelist() const { return whitelist_; }
    static QStringList defaultTopicWhitelist();

    bool attach(RobotMessageBus* bus, RobotMessageTransport* transport, QString* errorMessage = nullptr);
    void detach();
    bool isAttached() const { return bus_ != nullptr; }

    quint64 sentCount() const { return sentCount_; }
    quint64 receivedCount() const { return receivedCount_; }
    /// 出向时载荷类型未登记编解码器的条数，与录制器的同名计数含义一致�?
    quint64 unencodableCount() const { return unencodableCount_; }
    /// 入向时无法反序列化的条数�?
    quint64 undecodableCount() const { return undecodableCount_; }

signals:
    void bridgeError(const QString& message);

private:
    bool acceptsTopic(const QString& topic) const;
    void onBusMessage(const RobotMessageEnvelope& envelope);
    void onTransportMessage(const QJsonObject& envelopeJson);

    QStringList whitelist_;
    RobotMessageBus* bus_ = nullptr;
    RobotMessageTransport* transport_ = nullptr;
    quint64 sentCount_ = 0;
    quint64 receivedCount_ = 0;
    quint64 unencodableCount_ = 0;
    quint64 undecodableCount_ = 0;
};

#endif
