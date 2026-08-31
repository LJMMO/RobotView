#include "comm/RobotCommGatewayClient.h"

#include "app/RobotAppPaths.h"

#include <QProcess>
#include <QTcpSocket>

#include <QCoreApplication>
#include <QDateTime>
#include <QDir>
#include <QEventLoop>
#include <QHostAddress>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonParseError>
#include <QProcess>
#include <QSet>
#include <QTcpSocket>
#include <QThread>
#include <QVector>

namespace
{
    const QString kWildcardPushKeyValue = QStringLiteral("*");

    bool responseSucceeded(const QJsonObject& response, QString* errorMessage)
    {
        if (response.value(QStringLiteral("success")).toBool())
        {
            return true;
        }
        if (errorMessage)
        {
            *errorMessage = response.value(QStringLiteral("message")).toString(
                QStringLiteral("Gateway request failed"));
        }
        return false;
    }
}

const QString RobotCommGatewayClient::kWildcardPushKey = kWildcardPushKeyValue;

RobotCommGatewayClient::RobotCommGatewayClient(QObject* parent)
    : QObject(parent)
    , gatewayProcess_(new QProcess(this))
    , rpcSocket_(new QTcpSocket(this))
    , pushSocket_(new QTcpSocket(this))
{
    connect(rpcSocket_, &QTcpSocket::readyRead, this, &RobotCommGatewayClient::onRpcReadyRead);
    connect(pushSocket_, &QTcpSocket::readyRead, this, &RobotCommGatewayClient::onPushReadyRead);
    connect(pushSocket_, &QTcpSocket::connected, this, [this]() {
        const QByteArray payload = kWildcardPushKey.toUtf8();
        pushSocket_->write(payload);
        pushSocket_->flush();
    });
}

RobotCommGatewayClient::~RobotCommGatewayClient()
{
    stopGateway();
}

bool RobotCommGatewayClient::ensureGatewayRunning(QString* errorMessage)
{
    if (rpcSocket_->state() == QAbstractSocket::ConnectedState && ping(errorMessage))
    {
        return true;
    }

    if (gatewayProcess_->state() == QProcess::NotRunning)
    {
        const QString executable = RobotAppPaths::bundledCommGatewayExecutablePath();
        if (!QDir().exists(executable))
        {
            if (errorMessage)
            {
                *errorMessage = QStringLiteral("未找到通讯网关: %1").arg(executable);
            }
            return false;
        }

        gatewayProcess_->setProgram(executable);
        gatewayProcess_->setArguments(
            {QStringLiteral("--rpc=%1").arg(rpcPort_),
             QStringLiteral("--push=%1").arg(pushPort_)});
        gatewayProcess_->setWorkingDirectory(RobotAppPaths::bundledCommGatewayDir());
        gatewayProcess_->start();
        if (!gatewayProcess_->waitForStarted(5000))
        {
            if (errorMessage)
            {
                *errorMessage = QStringLiteral("启动通讯网关失败");
            }
            return false;
        }
    }

    for (int attempt = 0; attempt < 20; ++attempt)
    {
        if (ping(errorMessage))
        {
            emit gatewayMessage(QStringLiteral("通讯网关已就绪"));
            return true;
        }
        QCoreApplication::processEvents(QEventLoop::AllEvents, 50);
        QThread::msleep(100);
    }

    if (errorMessage && errorMessage->isEmpty())
    {
        *errorMessage = QStringLiteral("通讯网关无响应");
    }
    return false;
}

void RobotCommGatewayClient::stopGateway()
{
    const QStringList sessionIds = sessionConnected_.keys();
    sessionConnected_.clear();
    sessionConnectionErrors_.clear();
    for (const QString& sessionId : sessionIds)
    {
        emit sessionConnectionChanged(sessionId, false, QString());
    }

    if (pushSocket_)
    {
        pushSocket_->disconnectFromHost();
    }
    pushBuffer_.clear();

    rpcSocket_->disconnectFromHost();
    if (gatewayProcess_->state() != QProcess::NotRunning)
    {
        gatewayProcess_->terminate();
        gatewayProcess_->waitForFinished(2000);
        if (gatewayProcess_->state() != QProcess::NotRunning)
        {
            gatewayProcess_->kill();
        }
    }
}

bool RobotCommGatewayClient::ping(QString* errorMessage)
{
    QJsonObject response;
    if (!sendRpcRequest(QJsonObject{{QStringLiteral("op"), QStringLiteral("ping")}}, &response, errorMessage))
    {
        return false;
    }
    return responseSucceeded(response, errorMessage);
}

bool RobotCommGatewayClient::connectSession(const RobotCommSession& session, QString* errorMessage)
{
    QJsonObject request;
    request.insert(QStringLiteral("op"), QStringLiteral("connect"));
    request.insert(QStringLiteral("sessionId"), session.id);
    request.insert(QStringLiteral("driver"), session.driver);
    request.insert(QStringLiteral("host"), session.host);
    request.insert(QStringLiteral("port"), session.port);
    request.insert(QStringLiteral("unitId"), session.unitId);
    request.insert(QStringLiteral("plcType"), session.plcType);
    request.insert(QStringLiteral("role"), robotCommRoleToString(session.role));

    QJsonObject response;
    if (!sendRpcRequest(request, &response, errorMessage))
    {
        sessionConnected_.insert(session.id, false);
        const QString message = errorMessage ? *errorMessage : QString();
        sessionConnectionErrors_.insert(session.id, message);
        emit sessionConnectionChanged(session.id, false, message);
        return false;
    }

    const bool connected = responseSucceeded(response, errorMessage);
    sessionConnected_.insert(session.id, connected);
    const QString message = connected ? QString() : (errorMessage ? *errorMessage : QString());
    if (connected)
    {
        sessionConnectionErrors_.remove(session.id);
    }
    else
    {
        sessionConnectionErrors_.insert(session.id, message);
    }
    emit sessionConnectionChanged(session.id, connected, message);
    return connected;
}

bool RobotCommGatewayClient::disconnectSession(const QString& sessionId, QString* errorMessage)
{
    QJsonObject request;
    request.insert(QStringLiteral("op"), QStringLiteral("disconnect"));
    request.insert(QStringLiteral("sessionId"), sessionId);

    QJsonObject response;
    if (!sendRpcRequest(request, &response, errorMessage))
    {
        return false;
    }
    const bool disconnected = responseSucceeded(response, errorMessage);
    if (disconnected)
    {
        sessionConnected_.remove(sessionId);
        sessionConnectionErrors_.remove(sessionId);
        emit sessionConnectionChanged(sessionId, false, QString());
    }
    return disconnected;
}

bool RobotCommGatewayClient::readValue(
    const RobotPhysicalEndpoint& endpoint,
    QVariant* value,
    QString* errorMessage)
{
    QJsonObject request;
    request.insert(QStringLiteral("op"), QStringLiteral("read"));
    request.insert(QStringLiteral("sessionId"), endpoint.sessionId);
    request.insert(QStringLiteral("endpointId"), endpoint.id);
    request.insert(QStringLiteral("address"), endpoint.address);
    request.insert(QStringLiteral("addressEnd"), endpoint.addressEnd);
    request.insert(QStringLiteral("length"), endpoint.quantity());
    request.insert(QStringLiteral("type"), robotCommDataTypeToString(endpoint.dataType));
    request.insert(QStringLiteral("modbusArea"), robotCommModbusAreaToString(endpoint.modbusArea));

    QJsonObject response;
    if (!sendRpcRequest(request, &response, errorMessage))
    {
        return false;
    }
    if (!responseSucceeded(response, errorMessage))
    {
        return false;
    }
    if (value)
    {
        *value = robotCommParseJsonValue(response.value(QStringLiteral("value")));
        cachedValues_.insert(endpoint.id, *value);
    }
    return true;
}

bool RobotCommGatewayClient::writeValue(
    const RobotPhysicalEndpoint& endpoint,
    const QVariant& value,
    QString* errorMessage)
{
    QJsonObject request;
    request.insert(QStringLiteral("op"), QStringLiteral("write"));
    request.insert(QStringLiteral("sessionId"), endpoint.sessionId);
    request.insert(QStringLiteral("endpointId"), endpoint.id);
    request.insert(QStringLiteral("address"), endpoint.address);
    request.insert(QStringLiteral("addressEnd"), endpoint.addressEnd);
    request.insert(QStringLiteral("length"), endpoint.quantity());
    request.insert(QStringLiteral("type"), robotCommDataTypeToString(endpoint.dataType));
    request.insert(QStringLiteral("modbusArea"), robotCommModbusAreaToString(endpoint.modbusArea));
    QJsonValue jsonValue;
    if (value.canConvert<QVariantList>() && value.toList().size() > 1)
    {
        QJsonArray arr;
        for (const QVariant& item : value.toList())
        {
            arr.append(endpoint.dataType == RobotCommDataType::Bool
                           ? QJsonValue(item.toBool())
                           : QJsonValue(item.toInt()));
        }
        jsonValue = arr;
    }
    else
    {
        jsonValue = endpoint.dataType == RobotCommDataType::Bool
                        ? QJsonValue(value.toBool())
                        : QJsonValue(value.toInt());
    }
    request.insert(QStringLiteral("value"), jsonValue);

    QJsonObject response;
    if (!sendRpcRequest(request, &response, errorMessage))
    {
        return false;
    }
    if (!responseSucceeded(response, errorMessage))
    {
        return false;
    }
    const QVariant stored = robotCommFillValue(endpoint.dataType, endpoint.quantity(), value);
    cachedValues_.insert(endpoint.id, stored);
    recentWrites_.insert(
        endpoint.id,
        qMakePair(stored, QDateTime::currentMSecsSinceEpoch()));
    return true;
}

bool RobotCommGatewayClient::subscribeEndpoint(const RobotPhysicalEndpoint& endpoint, QString* errorMessage)
{
    QJsonObject request;
    request.insert(QStringLiteral("op"), QStringLiteral("subscribe"));
    request.insert(QStringLiteral("endpointId"), endpoint.id);
    request.insert(QStringLiteral("sessionId"), endpoint.sessionId);
    request.insert(QStringLiteral("address"), endpoint.address);
    request.insert(QStringLiteral("addressEnd"), endpoint.addressEnd);
    request.insert(QStringLiteral("length"), endpoint.quantity());
    request.insert(QStringLiteral("type"), robotCommDataTypeToString(endpoint.dataType));
    request.insert(QStringLiteral("modbusArea"), robotCommModbusAreaToString(endpoint.modbusArea));
    request.insert(QStringLiteral("pollMs"), endpoint.pollMs);
    request.insert(QStringLiteral("pushKey"), endpoint.pushKey.isEmpty() ? endpoint.id : endpoint.pushKey);

    QJsonObject response;
    if (!sendRpcRequest(request, &response, errorMessage))
    {
        return false;
    }
    return responseSucceeded(response, errorMessage);
}

bool RobotCommGatewayClient::syncSubscriptions(
    const QVector<RobotPhysicalEndpoint>& endpoints,
    QHash<QString, QVariant>* initialValues,
    QString* errorMessage)
{
    QJsonArray endpointArray;
    for (const RobotPhysicalEndpoint& endpoint : endpoints)
    {
        QJsonObject item;
        item.insert(QStringLiteral("endpointId"), endpoint.id);
        item.insert(QStringLiteral("sessionId"), endpoint.sessionId);
        item.insert(QStringLiteral("address"), endpoint.address);
        item.insert(QStringLiteral("addressEnd"), endpoint.addressEnd);
        item.insert(QStringLiteral("length"), endpoint.quantity());
        item.insert(QStringLiteral("type"), robotCommDataTypeToString(endpoint.dataType));
        item.insert(QStringLiteral("modbusArea"), robotCommModbusAreaToString(endpoint.modbusArea));
        item.insert(QStringLiteral("pollMs"), endpoint.pollMs);
        item.insert(
            QStringLiteral("pushKey"),
            endpoint.pushKey.isEmpty() ? endpoint.id : endpoint.pushKey);
        endpointArray.append(item);
    }

    QJsonObject request;
    request.insert(QStringLiteral("op"), QStringLiteral("syncSubscriptions"));
    request.insert(QStringLiteral("endpoints"), endpointArray);

    QJsonObject response;
    if (!sendRpcRequest(request, &response, errorMessage))
    {
        return false;
    }
    if (!responseSucceeded(response, errorMessage))
    {
        return false;
    }

    QHash<QString, QVariant> values;
    const QJsonArray valuesArray = response.value(QStringLiteral("values")).toArray();
    for (const QJsonValue& itemValue : valuesArray)
    {
        if (!itemValue.isObject())
        {
            continue;
        }
        const QJsonObject item = itemValue.toObject();
        const QString endpointId = item.value(QStringLiteral("endpointId")).toString();
        if (endpointId.isEmpty())
        {
            continue;
        }
        values.insert(endpointId, robotCommParseJsonValue(item.value(QStringLiteral("value"))));
    }

    applyEndpointValues(values);
    if (initialValues)
    {
        *initialValues = values;
    }
    return true;
}

bool RobotCommGatewayClient::unsubscribeEndpoint(const QString& endpointId, QString* errorMessage)
{
    QJsonObject request;
    request.insert(QStringLiteral("op"), QStringLiteral("unsubscribe"));
    request.insert(QStringLiteral("endpointId"), endpointId);

    QJsonObject response;
    if (!sendRpcRequest(request, &response, errorMessage))
    {
        return false;
    }
    return responseSucceeded(response, errorMessage);
}

void RobotCommGatewayClient::ensurePushStream()
{
    if (pushSocket_->state() == QAbstractSocket::ConnectedState ||
        pushSocket_->state() == QAbstractSocket::ConnectingState)
    {
        return;
    }

    pushBuffer_.clear();
    pushSocket_->connectToHost(QHostAddress::LocalHost, static_cast<quint16>(pushPort_));
}

QVariant RobotCommGatewayClient::cachedValue(const QString& endpointId) const
{
    return cachedValues_.value(endpointId);
}

bool RobotCommGatewayClient::isSessionConnected(const QString& sessionId) const
{
    return sessionConnected_.value(sessionId, false);
}

QString RobotCommGatewayClient::sessionConnectionError(const QString& sessionId) const
{
    return sessionConnectionErrors_.value(sessionId);
}

bool RobotCommGatewayClient::ensureRpcConnected(QString* errorMessage)
{
    if (rpcSocket_->state() == QAbstractSocket::ConnectedState)
    {
        return true;
    }

    rpcSocket_->connectToHost(QHostAddress::LocalHost, static_cast<quint16>(rpcPort_));
    if (!rpcSocket_->waitForConnected(3000))
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("无法连接 RPC 端口 %1").arg(rpcPort_);
        }
        return false;
    }
    return true;
}

bool RobotCommGatewayClient::sendRpcRequest(
    const QJsonObject& request,
    QJsonObject* response,
    QString* errorMessage)
{
    if (!ensureRpcConnected(errorMessage))
    {
        return false;
    }

    const QByteArray payload = QJsonDocument(request).toJson(QJsonDocument::Compact) + '\n';
    if (rpcSocket_->write(payload) != payload.size() || !rpcSocket_->waitForBytesWritten(3000))
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("RPC 写入失败");
        }
        return false;
    }

    rpcBuffer_.clear();
    while (rpcSocket_->waitForReadyRead(5000))
    {
        rpcBuffer_.append(rpcSocket_->readAll());
        const int newlineIndex = rpcBuffer_.indexOf('\n');
        if (newlineIndex < 0)
        {
            continue;
        }

        QJsonParseError parseError;
        const QJsonDocument document = QJsonDocument::fromJson(
            rpcBuffer_.left(newlineIndex),
            &parseError);
        if (parseError.error != QJsonParseError::NoError || !document.isObject())
        {
            if (errorMessage)
            {
                *errorMessage = QStringLiteral("RPC 响应解析失败");
            }
            return false;
        }
        if (response)
        {
            *response = document.object();
        }
        return true;
    }

    if (errorMessage)
    {
        *errorMessage = QStringLiteral("RPC 响应超时");
    }
    return false;
}

void RobotCommGatewayClient::onPushReadyRead()
{
    pushBuffer_.append(pushSocket_->readAll());
    while (true)
    {
        const int newlineIndex = pushBuffer_.indexOf('\n');
        if (newlineIndex < 0)
        {
            break;
        }
        handlePushPayload(pushBuffer_.left(newlineIndex));
        pushBuffer_.remove(0, newlineIndex + 1);
    }
}

void RobotCommGatewayClient::onRpcReadyRead()
{
}

void RobotCommGatewayClient::handlePushPayload(const QByteArray& line)
{
    QJsonParseError parseError;
    const QJsonDocument document = QJsonDocument::fromJson(line, &parseError);
    if (parseError.error != QJsonParseError::NoError || !document.isObject())
    {
        return;
    }

    const QJsonObject object = document.object();
    const QJsonArray batch = object.value(QStringLiteral("batch")).toArray();
    if (!batch.isEmpty())
    {
        QHash<QString, QVariant> values;
        for (const QJsonValue& itemValue : batch)
        {
            if (!itemValue.isObject())
            {
                continue;
            }
            const QJsonObject item = itemValue.toObject();
            const QString endpointId = item.value(QStringLiteral("endpointId")).toString();
            if (endpointId.isEmpty())
            {
                continue;
            }
            values.insert(endpointId, robotCommParseJsonValue(item.value(QStringLiteral("value"))));
        }
        applyEndpointValues(values);
        return;
    }

    const QString endpointId = object.value(QStringLiteral("endpointId")).toString();
    if (endpointId.isEmpty())
    {
        return;
    }

    applyEndpointValue(endpointId, robotCommParseJsonValue(object.value(QStringLiteral("value"))), true);
}

void RobotCommGatewayClient::applyEndpointValue(
    const QString& endpointId,
    const QVariant& value,
    bool emitSingle)
{
    if (!shouldAcceptPushedValue(endpointId, value))
    {
        return;
    }
    cachedValues_.insert(endpointId, value);
    if (emitSingle)
    {
        emit endpointValueChanged(endpointId, value);
    }
}

void RobotCommGatewayClient::applyEndpointValues(const QHash<QString, QVariant>& values)
{
    QHash<QString, QVariant> accepted;
    for (auto it = values.constBegin(); it != values.constEnd(); ++it)
    {
        if (!shouldAcceptPushedValue(it.key(), it.value()))
        {
            continue;
        }
        cachedValues_.insert(it.key(), it.value());
        accepted.insert(it.key(), it.value());
    }
    if (accepted.isEmpty())
    {
        return;
    }
    emit endpointValuesBatchChanged(accepted);
}

bool RobotCommGatewayClient::shouldAcceptPushedValue(
    const QString& endpointId,
    const QVariant& value) const
{
    const auto it = recentWrites_.constFind(endpointId);
    if (it == recentWrites_.constEnd())
    {
        return true;
    }
    const qint64 ageMs = QDateTime::currentMSecsSinceEpoch() - it.value().second;
    if (ageMs > 1500)
    {
        return true;
    }
    const QVariant held = it.value().first;
    if (held.type() == QVariant::List || value.type() == QVariant::List)
    {
        return held == value;
    }
    if (held.toInt() == value.toInt() && held.toBool() == value.toBool())
    {
        return true;
    }
    if (held == value)
    {
        return true;
    }
    return false;
}
