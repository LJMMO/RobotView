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
#include <QVariant>
#include <QVector>

class QProcess;
class QTcpSocket;

class ROBOTDEVICECOMM_API RobotCommGatewayClient : public QObject
{
    Q_OBJECT

public:
    static const QString kWildcardPushKey;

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

    bool isSessionConnected(const QString& sessionId) const;
    QString sessionConnectionError(const QString& sessionId) const;

signals:
    void gatewayMessage(const QString& message);
    void endpointValueChanged(const QString& endpointId, const QVariant& value);
    void endpointValuesBatchChanged(const QHash<QString, QVariant>& values);
    void sessionConnectionChanged(
        const QString& sessionId,
        bool connected,
        const QString& errorMessage);

private slots:
    void onRpcReadyRead();
    void onPushReadyRead();

private:
    bool sendRpcRequest(const QJsonObject& request, QJsonObject* response, QString* errorMessage);
    bool ensureRpcConnected(QString* errorMessage);
    void handlePushPayload(const QByteArray& line);
    void applyEndpointValue(const QString& endpointId, const QVariant& value, bool emitSingle);
    void applyEndpointValues(const QHash<QString, QVariant>& values);
    bool shouldAcceptPushedValue(const QString& endpointId, const QVariant& value) const;

    QProcess* gatewayProcess_ = nullptr;
    QTcpSocket* rpcSocket_ = nullptr;
    QTcpSocket* pushSocket_ = nullptr;
    QByteArray rpcBuffer_;
    QByteArray pushBuffer_;
    QHash<QString, QVariant> cachedValues_;
    QHash<QString, QPair<QVariant, qint64>> recentWrites_;
    QHash<QString, bool> sessionConnected_;
    QHash<QString, QString> sessionConnectionErrors_;
    int rpcPort_ = 17840;
    int pushPort_ = 17841;
};

#endif // _ROBOTDEVICECOMM_GATEWAY_CLIENT_H_
