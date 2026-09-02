#ifndef _ROBOTDEVICECOMM_BINDING_ENGINE_H_
#define _ROBOTDEVICECOMM_BINDING_ENGINE_H_
#include "RobotExport.h"

#include "comm/RobotCommTypes.h"

#include <QHash>
#include <QObject>
#include <QSet>
#include <QVariant>

#include <functional>
#include <mutex>

class RobotCommGatewayClient;

class ROBOTDEVICECOMM_API RobotSignalBindingEngine : public QObject
{
    Q_OBJECT

public:
    explicit RobotSignalBindingEngine(RobotCommGatewayClient* gatewayClient, QObject* parent = nullptr);

    RobotSignalGraph& graph() { return graph_; }
    const RobotSignalGraph& graph() const { return graph_; }
    void setGraph(const RobotSignalGraph& graph);

    RobotCommRunMode runMode() const { return graph_.runMode; }
    void setRunMode(RobotCommRunMode mode);

    bool ensureReady(QString* errorMessage = nullptr);
    bool connectAllSessions(QString* errorMessage = nullptr);
    void refreshSubscriptions();

    bool isSessionConnected(const QString& sessionId) const;
    QString sessionConnectionError(const QString& sessionId) const;

    bool writeVirtualSignal(const QString& signalName, bool value, QString* errorMessage = nullptr);
    bool writeVirtualSignal(const QString& signalName, const QVariant& value, QString* errorMessage = nullptr);
    bool setVirtualSignalValue(
        const QString& virtualId,
        const QVariant& value,
        bool forcePropagate = false,
        QString* errorMessage = nullptr);
    bool syncVirtualSignalOutward(const QString& virtualId, const QVariant& value, QString* errorMessage = nullptr);
    bool syncVirtualBindings(const QString& virtualId, bool force, QString* errorMessage = nullptr);
    bool syncBinding(const RobotSignalBinding& binding, bool force, QString* errorMessage = nullptr);
    void syncAllAutoBindings();
    bool setObjectValue(const QString& objectId, const QVariant& value, QString* errorMessage = nullptr);
    bool readLiveValue(const QString& objectId, QVariant* value, QString* errorMessage = nullptr);
    bool readPhysicalLive(const RobotPhysicalEndpoint& endpoint, QVariant* value, QString* errorMessage = nullptr);
    void readPhysicalLiveAsync(
        const RobotPhysicalEndpoint& endpoint,
        const std::function<void(bool ok, const QVariant& value, const QString& error)>& callback);
    bool writePhysicalLive(const RobotPhysicalEndpoint& endpoint, const QVariant& value, QString* errorMessage = nullptr);
    void writePhysicalLiveAsync(
        const RobotPhysicalEndpoint& endpoint,
        const QVariant& value,
        const std::function<void(bool ok, const QString& error)>& callback);
    bool readVirtualSignal(const QString& signalName, QVariant* value, QString* errorMessage = nullptr);
    bool waitConditionMet(const QString& signalName, bool expectedValue, QString* errorMessage = nullptr);
    bool waitRegisterEqual(const QString& signalName, int expectedValue, QString* errorMessage = nullptr);
    QVariant cachedObjectValue(const QString& objectId) const;

signals:
    void graphChanged();
    void endpointValueChanged(const QString& endpointId, const QVariant& value);
    void endpointValuesBatchChanged(const QHash<QString, QVariant>& values);
    void virtualValueChanged(const QString& virtualId, const QVariant& value);
    void sessionConnectionChanged(
        const QString& sessionId,
        bool connected,
        const QString& errorMessage);
    void statusMessage(const QString& message);

private slots:
    void onGatewayEndpointValuesBatchChanged(const QHash<QString, QVariant>& values);

private:
    bool writePhysicalEndpoint(const RobotPhysicalEndpoint& endpoint, const QVariant& value, QString* errorMessage);
    bool readPhysicalEndpoint(
        const RobotPhysicalEndpoint& endpoint,
        QVariant* value,
        QString* errorMessage,
        bool bypassCache = false);
    bool writeObjectValue(
        const QString& objectId,
        const QVariant& value,
        QSet<QString>* visited,
        QString* errorMessage,
        bool persistPhysical);
    bool shouldAutoSync(const RobotSignalBinding& binding) const;
    QVariant coerceForObject(const QString& objectId, const QVariant& value) const;
    void applyPhysicalAutoSync(const QString& endpointId, const QVariant& value);
    bool propagateVirtualOutward(
        const QString& virtualId,
        const QVariant& value,
        QSet<QString>* visited,
        QString* errorMessage,
        bool persistPhysical);
    static QVariant maybeInvert(const QVariant& value, bool invert);

    RobotCommGatewayClient* gatewayClient_ = nullptr;
    RobotSignalGraph graph_;
    mutable std::mutex virtualValuesMutex_;
    QHash<QString, QVariant> virtualValues_;
};

#endif // _ROBOTDEVICECOMM_BINDING_ENGINE_H_
