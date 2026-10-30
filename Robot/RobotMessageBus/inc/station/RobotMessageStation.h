#ifndef _ROBOTMESSAGEBUS_MESSAGE_STATION_H_
#define _ROBOTMESSAGEBUS_MESSAGE_STATION_H_
#include "RobotExport.h"

#include "msg/RobotMessageBus.h"
#include "msg/RobotPropertyPayload.h"
#include "msg/RobotUndoManager.h"
#include "station/RobotMessageHandlerRegistry.h"
#include "station/RobotServiceContext.h"

#include <QObject>
#include <QVector>

#include <functional>

/// 信息站门面：Bus + Registry + dispatch 订阅。
class ROBOTMESSAGEBUS_API RobotMessageStation : public QObject
{
    Q_OBJECT

public:
    using PropertyCommitBaselineProvider = std::function<RobotPropertyPayload(const QString& pageId)>;
    using ActiveArmIdProvider = std::function<QString()>;

    explicit RobotMessageStation(QObject* parent = nullptr);

    void setBus(RobotMessageBus* bus);
    void setUndoManager(RobotUndoManager* manager);
    void setPropertyCommitBaselineProvider(PropertyCommitBaselineProvider provider);
    void setActiveArmIdProvider(ActiveArmIdProvider provider);
    RobotMessageBus* bus() const { return bus_; }
    RobotUndoManager* undoManager() const { return undoManager_; }
    RobotMessageHandlerRegistry& registry() { return registry_; }
    const RobotMessageHandlerRegistry& registry() const { return registry_; }
    RobotServiceContext& serviceContext() { return serviceContext_; }
    const RobotServiceContext& serviceContext() const { return serviceContext_; }

    void attachDispatch();
    void detachDispatch();

    void publish(const QString& topic, const QString& sourceModuleId, const RobotPropertyPayload& payload) const;

private:
    void dispatchEnvelope(const RobotMessageEnvelope& envelope);

    RobotMessageBus* bus_ = nullptr;
    RobotUndoManager* undoManager_ = nullptr;
    RobotMessageHandlerRegistry registry_;
    RobotServiceContext serviceContext_;
    QVector<RobotMessageBus::SubscriptionId> dispatchSubscriptions_;
    PropertyCommitBaselineProvider propertyCommitBaselineProvider_;
    ActiveArmIdProvider activeArmIdProvider_;
};

#endif
