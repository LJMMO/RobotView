#include "comm/RobotSignalBindingEngine.h"

#include "comm/RobotCommGatewayClient.h"

#include <QCoreApplication>
#include <QtConcurrentRun>

RobotSignalBindingEngine::RobotSignalBindingEngine(
    RobotCommGatewayClient* gatewayClient,
    QObject* parent)
    : QObject(parent)
    , gatewayClient_(gatewayClient)
{
    if (gatewayClient_)
    {
        connect(
            gatewayClient_,
            &RobotCommGatewayClient::endpointValuesBatchChanged,
            this,
            &RobotSignalBindingEngine::onGatewayEndpointValuesBatchChanged);
        connect(
            gatewayClient_,
            &RobotCommGatewayClient::sessionConnectionChanged,
            this,
            &RobotSignalBindingEngine::sessionConnectionChanged);
    }
}

void RobotSignalBindingEngine::setGraph(const RobotSignalGraph& graph)
{
    graph_ = graph;
    emit graphChanged();
}

void RobotSignalBindingEngine::setRunMode(RobotCommRunMode mode)
{
    if (graph_.runMode == mode)
    {
        return;
    }
    graph_.runMode = mode;
    emit graphChanged();
}

bool RobotSignalBindingEngine::ensureReady(QString* errorMessage)
{
    if (!gatewayClient_)
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("通讯客户端未初始化");
        }
        return false;
    }
    return gatewayClient_->ensureGatewayRunning(errorMessage);
}

bool RobotSignalBindingEngine::connectAllSessions(QString* errorMessage)
{
    if (!ensureReady(errorMessage))
    {
        return false;
    }

    if (graph_.runMode == RobotCommRunMode::Simulate)
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("仿真模式下无需连接 PLC");
        }
        emit statusMessage(QStringLiteral("仿真模式下无需连接 PLC"));
        return true;
    }

    QStringList failures;
    int connectedCount = 0;
    int enabledCount = 0;

    for (const RobotCommSession& session : graph_.sessions)
    {
        if (!session.enabled)
        {
            continue;
        }
        ++enabledCount;

        QString sessionError;
        if (gatewayClient_->connectSession(session, &sessionError))
        {
            ++connectedCount;
        }
        else
        {
            failures.append(
                QStringLiteral("%1: %2")
                    .arg(session.name, sessionError.isEmpty() ? QStringLiteral("连接失败") : sessionError));
        }
    }

    refreshSubscriptions();

    if (enabledCount == 0)
    {
        const QString message = QStringLiteral("没有启用的通讯会话");
        if (errorMessage)
        {
            *errorMessage = message;
        }
        emit statusMessage(message);
        return false;
    }

    if (failures.isEmpty())
    {
        const QString message =
            QStringLiteral("全部连接成功 (%1/%2)").arg(connectedCount).arg(enabledCount);
        emit statusMessage(message);
        return true;
    }

    const QString message =
        QStringLiteral("部分连接失败 (%1/%2): %3")
            .arg(connectedCount)
            .arg(enabledCount)
            .arg(failures.join(QStringLiteral("; ")));
    if (errorMessage)
    {
        *errorMessage = message;
    }
    emit statusMessage(message);
    return false;
}

bool RobotSignalBindingEngine::isSessionConnected(const QString& sessionId) const
{
    return gatewayClient_ && gatewayClient_->isSessionConnected(sessionId);
}

QString RobotSignalBindingEngine::sessionConnectionError(const QString& sessionId) const
{
    return gatewayClient_ ? gatewayClient_->sessionConnectionError(sessionId) : QString();
}

void RobotSignalBindingEngine::refreshSubscriptions()
{
    if (!gatewayClient_ || graph_.runMode == RobotCommRunMode::Simulate)
    {
        return;
    }

    gatewayClient_->ensurePushStream();

    QHash<QString, QVariant> initialValues;
    QString error;
    if (!gatewayClient_->syncSubscriptions(graph_.endpoints, &initialValues, &error))
    {
        if (!error.isEmpty())
        {
            emit statusMessage(error);
        }
        return;
    }

    if (!initialValues.isEmpty())
    {
        emit endpointValuesBatchChanged(initialValues);
        for (auto it = initialValues.constBegin(); it != initialValues.constEnd(); ++it)
        {
            virtualValues_.insert(it.key(), it.value());
            emit endpointValueChanged(it.key(), it.value());
        }
        syncAllAutoBindings();
    }
}

bool RobotSignalBindingEngine::writeVirtualSignal(
    const QString& signalName,
    bool value,
    QString* errorMessage)
{
    return writeVirtualSignal(signalName, QVariant(value), errorMessage);
}

bool RobotSignalBindingEngine::writeVirtualSignal(
    const QString& signalName,
    const QVariant& value,
    QString* errorMessage)
{
    const RobotVirtualSignal* virtualSignal = graph_.findVirtualByName(signalName);
    if (!virtualSignal)
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("未找到虚拟信号: %1").arg(signalName);
        }
        return false;
    }

    return setVirtualSignalValue(virtualSignal->id, value, true, errorMessage);
}

bool RobotSignalBindingEngine::setVirtualSignalValue(
    const QString& virtualId,
    const QVariant& value,
    bool forcePropagate,
    QString* errorMessage)
{
    const RobotVirtualSignal* virtualSignal = graph_.findVirtualSignal(virtualId);
    if (!virtualSignal)
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("未找到虚拟信号");
        }
        return false;
    }

    const QVariant coerced = coerceForObject(virtualId, value);
    virtualValues_.insert(virtualId, coerced);
    emit virtualValueChanged(virtualId, coerced);

    const bool autoMode = virtualSignal->syncMode == RobotVirtualSignalSyncMode::Auto;
    if (forcePropagate || autoMode)
    {
        return syncVirtualBindings(virtualId, forcePropagate || autoMode, errorMessage);
    }
    return true;
}

bool RobotSignalBindingEngine::syncVirtualSignalOutward(
    const QString& virtualId,
    const QVariant& value,
    QString* errorMessage)
{
    const QVariant coerced = coerceForObject(virtualId, value);
    virtualValues_.insert(virtualId, coerced);
    emit virtualValueChanged(virtualId, coerced);
    return syncVirtualBindings(virtualId, true, errorMessage);
}

bool RobotSignalBindingEngine::syncVirtualBindings(
    const QString& virtualId,
    bool force,
    QString* errorMessage)
{
    bool ok = true;
    for (const RobotSignalBinding& binding : graph_.bindings)
    {
        if (binding.sourceId != virtualId && binding.targetId != virtualId)
        {
            continue;
        }
        if (!syncBinding(binding, force, errorMessage))
        {
            ok = false;
        }
    }
    return ok;
}

bool RobotSignalBindingEngine::shouldAutoSync(const RobotSignalBinding& binding) const
{
    if (const RobotVirtualSignal* source = graph_.findVirtualSignal(binding.sourceId))
    {
        return source->syncMode == RobotVirtualSignalSyncMode::Auto;
    }
    if (const RobotVirtualSignal* target = graph_.findVirtualSignal(binding.targetId))
    {
        return target->syncMode == RobotVirtualSignalSyncMode::Auto;
    }
    return false;
}

QVariant RobotSignalBindingEngine::coerceForObject(const QString& objectId, const QVariant& value) const
{
    RobotCommDataType dataType = RobotCommDataType::Int;
    int quantity = 1;
    if (const RobotVirtualSignal* signal = graph_.findVirtualSignal(objectId))
    {
        dataType = signal->dataType;
        quantity = signal->quantity();
    }
    else if (const RobotPhysicalEndpoint* endpoint = graph_.findEndpoint(objectId))
    {
        dataType = endpoint->dataType;
        quantity = endpoint->quantity();
    }

    if (value.type() == QVariant::List)
    {
        QVariantList items = value.toList();
        for (QVariant& item : items)
        {
            item = dataType == RobotCommDataType::Bool
                       ? QVariant(item.type() == QVariant::Bool ? item.toBool() : item.toInt() != 0)
                       : QVariant(item.toInt());
        }
        if (items.size() == quantity)
        {
            return quantity <= 1 ? (items.isEmpty() ? QVariant() : items.first()) : QVariant(items);
        }
        return robotCommFillValue(dataType, quantity, items.isEmpty() ? QVariant(0) : items.first());
    }

    return robotCommFillValue(dataType, quantity, value);
}

bool RobotSignalBindingEngine::syncBinding(
    const RobotSignalBinding& binding,
    bool force,
    QString* errorMessage)
{
    if (!force && !shouldAutoSync(binding))
    {
        return true;
    }

    if (force)
    {
        if (const RobotPhysicalEndpoint* sourceEndpoint = graph_.findEndpoint(binding.sourceId))
        {
            QVariant live;
            if (!readPhysicalLive(*sourceEndpoint, &live, errorMessage))
            {
                return false;
            }
            virtualValues_.insert(sourceEndpoint->id, live);
            emit endpointValueChanged(sourceEndpoint->id, live);
        }
    }

    const QVariant raw = cachedObjectValue(binding.sourceId);
    if (!raw.isValid())
    {
        return true;
    }

    const QVariant value = coerceForObject(binding.targetId, maybeInvert(raw, binding.invert));
    QSet<QString> visited;
    visited.insert(binding.sourceId);
    return writeObjectValue(binding.targetId, value, &visited, errorMessage, true);
}

void RobotSignalBindingEngine::syncAllAutoBindings()
{
    for (const RobotSignalBinding& binding : graph_.bindings)
    {
        syncBinding(binding, false, nullptr);
    }
}

bool RobotSignalBindingEngine::setObjectValue(
    const QString& objectId,
    const QVariant& value,
    QString* errorMessage)
{
    if (graph_.findVirtualSignal(objectId))
    {
        return setVirtualSignalValue(objectId, value, true, errorMessage);
    }

    QSet<QString> visited;
    return writeObjectValue(objectId, value, &visited, errorMessage, true);
}

bool RobotSignalBindingEngine::readVirtualSignal(
    const QString& signalName,
    QVariant* value,
    QString* errorMessage)
{
    const RobotVirtualSignal* virtualSignal = graph_.findVirtualByName(signalName);
    if (!virtualSignal)
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("未找到虚拟信号: %1").arg(signalName);
        }
        return false;
    }

    const QVariant cached = cachedObjectValue(virtualSignal->id);
    if (cached.isValid())
    {
        if (value)
        {
            *value = cached;
        }
        return true;
    }

    for (const RobotSignalBinding& binding : graph_.bindings)
    {
        if (binding.sourceId != virtualSignal->id && binding.targetId != virtualSignal->id)
        {
            continue;
        }
        const QString otherId =
            binding.sourceId == virtualSignal->id ? binding.targetId : binding.sourceId;
        if (const RobotPhysicalEndpoint* endpoint = graph_.findEndpoint(otherId))
        {
            QVariant physicalValue;
            if (!readPhysicalEndpoint(*endpoint, &physicalValue, errorMessage))
            {
                continue;
            }
            if (value)
            {
                *value = maybeInvert(physicalValue, binding.invert);
            }
            return true;
        }
    }

    if (value)
    {
        *value = virtualSignal->dataType == RobotCommDataType::Bool ? QVariant(false) : QVariant(0);
    }
    return true;
}

bool RobotSignalBindingEngine::waitConditionMet(
    const QString& signalName,
    bool expectedValue,
    QString* errorMessage)
{
    QVariant value;
    if (!readVirtualSignal(signalName, &value, errorMessage))
    {
        return false;
    }

    if (value.type() == QVariant::Bool || value.canConvert<bool>())
    {
        if (value.type() == QVariant::Bool)
        {
            return value.toBool() == expectedValue;
        }
    }
    if (value.canConvert<int>())
    {
        return (value.toInt() != 0) == expectedValue;
    }
    return false;
}

bool RobotSignalBindingEngine::waitRegisterEqual(
    const QString& signalName,
    int expectedValue,
    QString* errorMessage)
{
    QVariant value;
    if (!readVirtualSignal(signalName, &value, errorMessage))
    {
        return false;
    }
    return value.toInt() == expectedValue;
}

QVariant RobotSignalBindingEngine::cachedObjectValue(const QString& objectId) const
{
    if (virtualValues_.contains(objectId))
    {
        return virtualValues_.value(objectId);
    }
    if (gatewayClient_)
    {
        const QVariant cached = gatewayClient_->cachedValue(objectId);
        if (cached.isValid())
        {
            return cached;
        }
    }
    return QVariant();
}

void RobotSignalBindingEngine::onGatewayEndpointValuesBatchChanged(
    const QHash<QString, QVariant>& values)
{
    emit endpointValuesBatchChanged(values);
    for (auto it = values.constBegin(); it != values.constEnd(); ++it)
    {
        virtualValues_.insert(it.key(), it.value());
        applyPhysicalAutoSync(it.key(), it.value());
    }
}

void RobotSignalBindingEngine::applyPhysicalAutoSync(
    const QString& endpointId,
    const QVariant& value)
{
    for (const RobotSignalBinding& binding : graph_.bindings)
    {
        if (binding.sourceId != endpointId)
        {
            continue;
        }
        if (!shouldAutoSync(binding))
        {
            continue;
        }

        const QVariant targetValue = coerceForObject(binding.targetId, maybeInvert(value, binding.invert));
        QSet<QString> visited;
        visited.insert(endpointId);
        writeObjectValue(binding.targetId, targetValue, &visited, nullptr, false);
    }
}

bool RobotSignalBindingEngine::propagateVirtualOutward(
    const QString& virtualId,
    const QVariant& value,
    QSet<QString>* visited,
    QString* errorMessage,
    bool persistPhysical)
{
    if (!visited)
    {
        return false;
    }

    for (const RobotSignalBinding& binding : graph_.bindings)
    {
        if (binding.sourceId != virtualId)
        {
            continue;
        }
        if (!writeObjectValue(
                binding.targetId,
                maybeInvert(value, binding.invert),
                visited,
                errorMessage,
                persistPhysical))
        {
            return false;
        }
    }
    return true;
}

bool RobotSignalBindingEngine::writePhysicalEndpoint(
    const RobotPhysicalEndpoint& endpoint,
    const QVariant& value,
    QString* errorMessage)
{
    if (graph_.runMode == RobotCommRunMode::Simulate)
    {
        return true;
    }
    if (!gatewayClient_)
    {
        return false;
    }

    const RobotCommSession* session = graph_.findSession(endpoint.sessionId);
    if (!session)
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("物理点所属会话不存在");
        }
        return false;
    }

    QString localError;
    if (!errorMessage)
    {
        errorMessage = &localError;
    }
    if (!gatewayClient_->writeValue(endpoint, value, errorMessage))
    {
        emit statusMessage(
            QStringLiteral("写入 %1 失败: %2")
                .arg(endpoint.name, errorMessage->isEmpty() ? QStringLiteral("未知错误") : *errorMessage));
        return false;
    }
    return true;
}

bool RobotSignalBindingEngine::readLiveValue(
    const QString& objectId,
    QVariant* value,
    QString* errorMessage)
{
    if (const RobotPhysicalEndpoint* endpoint = graph_.findEndpoint(objectId))
    {
        return readPhysicalLive(*endpoint, value, errorMessage);
    }

    const RobotVirtualSignal* virtualSignal = graph_.findVirtualSignal(objectId);
    if (!virtualSignal)
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("未找到对象");
        }
        return false;
    }

    const RobotPhysicalEndpoint* physical = nullptr;
    bool invert = false;
    for (const RobotSignalBinding& binding : graph_.bindings)
    {
        if (binding.sourceId != objectId && binding.targetId != objectId)
        {
            continue;
        }
        const QString otherId = binding.sourceId == objectId ? binding.targetId : binding.sourceId;
        if (const RobotPhysicalEndpoint* endpoint = graph_.findEndpoint(otherId))
        {
            physical = endpoint;
            invert = binding.invert;
            if (binding.sourceId == endpoint->id)
            {
                break;
            }
        }
    }

    if (physical)
    {
        QVariant physicalValue;
        if (!readPhysicalLive(*physical, &physicalValue, errorMessage))
        {
            return false;
        }
        if (value)
        {
            *value = coerceForObject(objectId, maybeInvert(physicalValue, invert));
        }
        return true;
    }

    const QVariant cached = cachedObjectValue(objectId);
    if (cached.isValid())
    {
        if (value)
        {
            *value = coerceForObject(objectId, cached);
        }
        return true;
    }

    if (value)
    {
        *value = robotCommFillValue(virtualSignal->dataType, virtualSignal->quantity(), QVariant(0));
    }
    return true;
}

bool RobotSignalBindingEngine::readPhysicalLive(
    const RobotPhysicalEndpoint& endpoint,
    QVariant* value,
    QString* errorMessage)
{
    return readPhysicalEndpoint(endpoint, value, errorMessage, true);
}

bool RobotSignalBindingEngine::writePhysicalLive(
    const RobotPhysicalEndpoint& endpoint,
    const QVariant& value,
    QString* errorMessage)
{
    const QVariant filled = robotCommFillValue(endpoint.dataType, endpoint.quantity(), value);
    if (!writePhysicalEndpoint(endpoint, filled, errorMessage))
    {
        return false;
    }
    {
        std::lock_guard<std::mutex> guard(virtualValuesMutex_);
        virtualValues_.insert(endpoint.id, filled);
    }
    emit endpointValueChanged(endpoint.id, filled);
    return true;
}

void RobotSignalBindingEngine::readPhysicalLiveAsync(
    const RobotPhysicalEndpoint& endpoint,
    const std::function<void(bool ok, const QVariant& value, const QString& error)>& callback)
{
    QtConcurrent::run([this, endpoint, callback]() {
        QVariant value;
        QString error;
        const bool ok = readPhysicalLive(endpoint, &value, &error);
        QMetaObject::invokeMethod(
            qApp,
            [callback, ok, value, error]() { callback(ok, value, error); },
            Qt::QueuedConnection);
    });
}

void RobotSignalBindingEngine::writePhysicalLiveAsync(
    const RobotPhysicalEndpoint& endpoint,
    const QVariant& value,
    const std::function<void(bool ok, const QString& error)>& callback)
{
    QtConcurrent::run([this, endpoint, value, callback]() {
        QString error;
        const bool ok = writePhysicalLive(endpoint, value, &error);
        QMetaObject::invokeMethod(
            qApp,
            [callback, ok, error]() { callback(ok, error); },
            Qt::QueuedConnection);
    });
}

bool RobotSignalBindingEngine::readPhysicalEndpoint(
    const RobotPhysicalEndpoint& endpoint,
    QVariant* value,
    QString* errorMessage,
    bool bypassCache)
{
    if (!gatewayClient_)
    {
        if (value && virtualValues_.contains(endpoint.id))
        {
            *value = virtualValues_.value(endpoint.id);
            return true;
        }
        return false;
    }

    if (!bypassCache)
    {
        const QVariant cachedValue = gatewayClient_->cachedValue(endpoint.id);
        if (cachedValue.isValid())
        {
            if (value)
            {
                *value = cachedValue;
            }
            return true;
        }
    }

    if (graph_.runMode == RobotCommRunMode::Simulate)
    {
        if (value)
        {
            *value = virtualValues_.value(endpoint.id);
        }
        return virtualValues_.contains(endpoint.id);
    }

    const RobotCommSession* session = graph_.findSession(endpoint.sessionId);
    if (!session)
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("物理点所属会话不存在");
        }
        return false;
    }

    return gatewayClient_->readValue(endpoint, value, errorMessage);
}

bool RobotSignalBindingEngine::writeObjectValue(
    const QString& objectId,
    const QVariant& value,
    QSet<QString>* visited,
    QString* errorMessage,
    bool persistPhysical)
{
    if (objectId.isEmpty() || !visited || visited->contains(objectId))
    {
        return true;
    }
    visited->insert(objectId);

    if (graph_.findVirtualSignal(objectId))
    {
        const QVariant coerced = coerceForObject(objectId, value);
        virtualValues_.insert(objectId, coerced);
        emit virtualValueChanged(objectId, coerced);
    }
    else if (const RobotPhysicalEndpoint* endpoint = graph_.findEndpoint(objectId))
    {
        const QVariant coerced = coerceForObject(objectId, value);
        if (persistPhysical &&
            graph_.runMode != RobotCommRunMode::Simulate &&
            !writePhysicalEndpoint(*endpoint, coerced, errorMessage))
        {
            return false;
        }
        virtualValues_.insert(objectId, coerced);
        emit endpointValueChanged(objectId, coerced);
    }

    for (const RobotSignalBinding& binding : graph_.bindings)
    {
        if (binding.sourceId != objectId)
        {
            continue;
        }
        if (!writeObjectValue(
                binding.targetId,
                maybeInvert(value, binding.invert),
                visited,
                errorMessage,
                persistPhysical))
        {
            return false;
        }
    }
    return true;
}

QVariant RobotSignalBindingEngine::maybeInvert(const QVariant& value, bool invert)
{
    if (!invert)
    {
        return value;
    }
    if (value.type() == QVariant::List)
    {
        QVariantList items = value.toList();
        for (QVariant& item : items)
        {
            if (item.type() == QVariant::Bool)
            {
                item = !item.toBool();
            }
        }
        return items;
    }
    if (value.type() == QVariant::Bool)
    {
        return !value.toBool();
    }
    return value;
}
