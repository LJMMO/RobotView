#include "comm/RobotCommGatewayClient.h"

#include "comm/RobotCommPushReader.h"
#include "comm/RobotCommRpcChannel.h"

#include "app/RobotAppPaths.h"

#include <QCoreApplication>
#include <QDateTime>
#include <QDir>
#include <QEventLoop>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonParseError>
#include <QProcess>
#include <QSet>
#include <QThread>
#include <QtConcurrentRun>
#include <QVector>

namespace
{
    constexpr int kRpcTimeoutMs = 5000;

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

RobotCommGatewayClient::RobotCommGatewayClient(QObject* parent)
    : QObject(parent)
    , gatewayProcess_(new QProcess(this))
    , rpcChannel_(new RobotCommRpcChannel)
    , pushReader_(new RobotCommPushReader(this))
{
    rpcChannel_->setUrl(rpcUrl_);
    rpcChannel_->setTimeoutMs(kRpcTimeoutMs);

    // push 流在 RobotCommPushReader 自己的 std::thread；RPC 同步路径仍在本线程，
    // 但 postRpcRequest 把阻塞操作排队到 QtConcurrent，避免对话框冻结 GUI。
    connect(
        pushReader_,
        &RobotCommPushReader::valuesReady,
        this,
        &RobotCommGatewayClient::drainPushedValues);
    connect(pushReader_, &RobotCommPushReader::streamError, this, &RobotCommGatewayClient::gatewayMessage);
}

RobotCommGatewayClient::~RobotCommGatewayClient()
{
    stopGateway();
    pushReader_->stop();
    rpcChannel_->close();
}

bool RobotCommGatewayClient::ensureGatewayRunning(QString* errorMessage)
{
    if (rpcChannel_->isOpen() && ping(errorMessage))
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
        // native-dir 指向本进程所在的 bin\x64(d)：nng.dll 只允许放在那里，网关自己
        // 的目录不放动态库，因此必须由宿主告知位置。
        gatewayProcess_->setArguments(
            {QStringLiteral("--rpc-url=%1").arg(rpcUrl_),
             QStringLiteral("--push-url=%1").arg(pushUrl_),
             QStringLiteral("--native-dir=%1").arg(QCoreApplication::applicationDirPath())});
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

    // 启动探测期把 RPC 超时压短：网关还没监听时每次 ping 都会走满超时，
    // 用业务超时（5 秒）乘 20 次会把界面卡住近两分钟。
    rpcChannel_->setTimeoutMs(300);
    for (int attempt = 0; attempt < 20; ++attempt)
    {
        if (ping(errorMessage))
        {
            rpcChannel_->setTimeoutMs(kRpcTimeoutMs);
            emit gatewayMessage(QStringLiteral("通讯网关已就绪"));
            return true;
        }
        QThread::msleep(100);
    }
    rpcChannel_->setTimeoutMs(kRpcTimeoutMs);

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

    pushReader_->stop();
    rpcChannel_->close();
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
    // 重复调用无害：地址未变且已在跑时直接返回。
    QString errorMessage;
    if (!pushReader_->start(pushUrl_, &errorMessage))
    {
        emit gatewayMessage(errorMessage);
    }
}

QVariant RobotCommGatewayClient::cachedValue(const QString& endpointId) const
{
    std::lock_guard<std::mutex> guard(cacheMutex_);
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

bool RobotCommGatewayClient::sendRpcRequest(
    const QJsonObject& request,
    QJsonObject* response,
    QString* errorMessage)
{
    if (!rpcChannel_->open(errorMessage))
    {
        return false;
    }

    QByteArray reply;
    if (!rpcChannel_->request(
            QJsonDocument(request).toJson(QJsonDocument::Compact),
            &reply,
            errorMessage))
    {
        return false;
    }

    QJsonParseError parseError;
    const QJsonDocument document = QJsonDocument::fromJson(reply, &parseError);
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

quint64 RobotCommGatewayClient::postRpcRequest(const QJsonObject& request)
{
    const quint64 requestId = nextRpcRequestId_.fetch_add(1, std::memory_order_relaxed);
    QtConcurrent::run([this, requestId, request]() {
        QJsonObject response;
        QString errorMessage;
        sendRpcRequest(request, &response, &errorMessage);
        QMetaObject::invokeMethod(
            this,
            "deliverRpcCompleted",
            Qt::QueuedConnection,
            Q_ARG(quint64, requestId),
            Q_ARG(QJsonObject, response),
            Q_ARG(QString, errorMessage));
    });
    return requestId;
}

void RobotCommGatewayClient::deliverRpcCompleted(
    quint64 requestId,
    QJsonObject response,
    QString errorMessage)
{
    emit rpcCompleted(requestId, std::move(response), std::move(errorMessage));
}

void RobotCommGatewayClient::drainPushedValues()
{
    // 唤醒信号不带数据，一次把 worker 队列取空，整批只走一次去抖与一次批量信号。
    applyEndpointValues(pushReader_->takeValues());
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
        {
            std::lock_guard<std::mutex> guard(cacheMutex_);
            cachedValues_.insert(it.key(), it.value());
        }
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
