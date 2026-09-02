#ifndef _ROBOTDEVICECOMM_GATEWAY_CLIENT_H_
#define _ROBOTDEVICECOMM_GATEWAY_CLIENT_H_
#include "RobotExport.h"

#include "comm/RobotCommTypes.h"

#include <QByteArray>
#include <QDateTime>
#include <QHash>
#include <QJsonObject>
#include <QObject>
#include <QPair>
#include <QStringList>
#include <QThread>
#include <QVariant>

#include <atomic>
#include <memory>
#include <mutex>

class QProcess;
class RobotCommPushReader;
class RobotCommRpcChannel;

class ROBOTDEVICECOMM_API RobotCommGatewayClient : public QObject
{
    Q_OBJECT

public:
    explicit RobotCommGatewayClient(QObject* parent = nullptr);
    ~RobotCommGatewayClient() override;

    bool ensureGatewayRunning(QString* errorMessage = nullptr);
    void stopGateway();

    bool ping(QString* errorMessage = nullptr);
    bool connectSession(const RobotCommSession& session, QString* errorMessage = nullptr);
    bool disconnectSession(const QString& sessionId, QString* errorMessage = nullptr);
    bool readValue(
        const RobotPhysicalEndpoint& endpoint,
        QVariant* value,
        QString* errorMessage = nullptr);
    bool writeValue(
        const RobotPhysicalEndpoint& endpoint,
        const QVariant& value,
        QString* errorMessage = nullptr);
    bool subscribeEndpoint(const RobotPhysicalEndpoint& endpoint, QString* errorMessage = nullptr);
    bool syncSubscriptions(
        const QVector<RobotPhysicalEndpoint>& endpoints,
        QHash<QString, QVariant>* initialValues = nullptr,
        QString* errorMessage = nullptr);
    bool unsubscribeEndpoint(const QString& endpointId, QString* errorMessage = nullptr);

    void ensurePushStream();
    QVariant cachedValue(const QString& endpointId) const;

    /// 异步 RPC：在网关 worker 线程执行，完成后发 rpcCompleted，不阻塞 GUI。
    quint64 postRpcRequest(const QJsonObject& request);

    bool isSessionConnected(const QString& sessionId) const;
    QString sessionConnectionError(const QString& sessionId) const;

signals:
    void gatewayMessage(const QString& message);
    /// push 值一律成批上报：worker 线程按突发取空，逐条上报会把消费线程的事件队列打满。
    void endpointValuesBatchChanged(const QHash<QString, QVariant>& values);
    void sessionConnectionChanged(
        const QString& sessionId,
        bool connected,
        const QString& errorMessage);
    void rpcCompleted(quint64 requestId, QJsonObject response, QString errorMessage);

private slots:
    void deliverRpcCompleted(quint64 requestId, QJsonObject response, QString errorMessage);
    /// push worker 的唤醒信号入口：一次取空 worker 队列后按批应用。
    void drainPushedValues();

private:
    bool sendRpcRequest(const QJsonObject& request, QJsonObject* response, QString* errorMessage);
    void applyEndpointValues(const QHash<QString, QVariant>& values);
    bool shouldAcceptPushedValue(const QString& endpointId, const QVariant& value) const;

    QProcess* gatewayProcess_ = nullptr;
    std::unique_ptr<RobotCommRpcChannel> rpcChannel_;
    RobotCommPushReader* pushReader_ = nullptr;
    std::atomic<quint64> nextRpcRequestId_{1};
    mutable std::mutex cacheMutex_;
    QHash<QString, QVariant> cachedValues_;
    QHash<QString, QPair<QVariant, qint64>> recentWrites_;
    QHash<QString, bool> sessionConnected_;
    QHash<QString, QString> sessionConnectionErrors_;
    // 同机默认走 IPC（Windows 上映射为命名管道），比 TCP 环回少一层协议栈。
    QString rpcUrl_ = QStringLiteral("ipc://robot-comm-gateway-rpc");
    QString pushUrl_ = QStringLiteral("ipc://robot-comm-gateway-push");
};

#endif // _ROBOTDEVICECOMM_GATEWAY_CLIENT_H_
