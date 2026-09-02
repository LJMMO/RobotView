#ifndef _ROBOTBACKEND_MESSAGE_TRANSPORT_H_
#define _ROBOTBACKEND_MESSAGE_TRANSPORT_H_
#include "RobotExport.h"

#include <QJsonObject>
#include <QObject>
#include <QString>

// 可插拔传输层�?
//
// 总线本身只管进程内分发；把消息送出进程是这一层的事。因为阶�?1 的信封已经可序列化，
// 换传输实现不影响任何业务代码：桥接器只要能把 QJsonObject 送出去、收回来�?
class ROBOTMESSAGEBUS_API RobotMessageTransport : public QObject
{
    Q_OBJECT

public:
    explicit RobotMessageTransport(QObject* parent = nullptr);
    ~RobotMessageTransport() override;

    /// 传输实现标识，出现在跨进程消息的来源串里，用于回环判定与排障�?
    virtual QString transportId() const = 0;

    virtual bool open(QString* errorMessage = nullptr) = 0;
    virtual void close() = 0;
    virtual bool isOpen() const = 0;

    /// 发出一条已序列化的信封。返�?false 表示本条被丢弃（例如尚未连接）�?
    virtual bool send(const QJsonObject& envelopeJson) = 0;

signals:
    /// 收到远端信封。实现方可从任意线程发出，Qt 会按接收方线程投递�?
    void received(const QJsonObject& envelopeJson);
    void transportError(const QString& message);
};

// 进程内回环传输。两个实例互指即可在同进程内模拟跨进程链路，用于测试与桥接自检�?
class ROBOTMESSAGEBUS_API RobotMessageLoopbackTransport : public RobotMessageTransport
{
    Q_OBJECT

public:
    explicit RobotMessageLoopbackTransport(QString id, QObject* parent = nullptr);

    /// 设置对端。未设置对端�?send 直接丢弃�?
    void setPeer(RobotMessageLoopbackTransport* peer) { peer_ = peer; }

    QString transportId() const override { return id_; }
    bool open(QString* errorMessage = nullptr) override;
    void close() override;
    bool isOpen() const override { return open_; }
    bool send(const QJsonObject& envelopeJson) override;

    /// 由对端调用，等价于「网络上来了一条」�?
    void deliver(const QJsonObject& envelopeJson);

private:
    QString id_;
    RobotMessageLoopbackTransport* peer_ = nullptr;
    bool open_ = false;
};

#endif
