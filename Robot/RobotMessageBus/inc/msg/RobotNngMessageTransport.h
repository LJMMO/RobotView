#ifndef _ROBOTBACKEND_NNG_MESSAGE_TRANSPORT_H_
#define _ROBOTBACKEND_NNG_MESSAGE_TRANSPORT_H_
#include "RobotExport.h"

#include "msg/RobotMessageTransport.h"

#include <QStringList>

#include <atomic>
#include <memory>
#include <thread>

// NNG pub/sub 传输。
//
// 用NNG 而非自己再写一套TCP：brokerless、IPC 下1 KB 载荷延迟小于 20 微秒。
// 自带分帧与重连，且pub/sub 与req/rep 同库，pull 语义（回调返回值）以后可以直接
// 用req/rep 表达，不必再造一套。
//
// 地址形如 "ipc://robot-bus-viewer"（同机拆进程）或 "tcp://0.0.0.0:17850"（多机）。
// 本端在publishAddress 上listen，对每个 subscribeAddress dial 一个sub 套接字，
// 因此启动顺序无关：NNG 的dial 默认后台重试。
class ROBOTMESSAGEBUS_API RobotNngMessageTransport : public RobotMessageTransport
{
    Q_OBJECT

public:
    explicit RobotNngMessageTransport(QString id, QObject* parent = nullptr);
    ~RobotNngMessageTransport() override;

    void setPublishAddress(const QString& address);
    QString publishAddress() const { return publishAddress_; }

    void setSubscribeAddresses(const QStringList& addresses);
    QStringList subscribeAddresses() const { return subscribeAddresses_; }

    QString transportId() const override { return id_; }
    bool open(QString* errorMessage = nullptr) override;
    void close() override;
    bool isOpen() const override;
    bool send(const QJsonObject& envelopeJson) override;

    quint64 droppedCount() const { return droppedCount_; }

private:
    struct Impl;

    void receiveLoop();

    QString id_;
    QString publishAddress_;
    QStringList subscribeAddresses_;
    std::unique_ptr<Impl> impl_;
    std::thread receiveThread_;
    std::atomic<bool> running_{false};
    std::atomic<quint64> droppedCount_{0};
};

#endif
