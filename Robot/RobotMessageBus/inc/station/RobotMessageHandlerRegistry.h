#ifndef _ROBOTMESSAGEBUS_HANDLER_REGISTRY_H_
#define _ROBOTMESSAGEBUS_HANDLER_REGISTRY_H_
#include "RobotExport.h"

#include "msg/RobotMessageEnvelope.h"
#include "station/RobotServiceContext.h"

#include <QHash>
#include <QString>
#include <QVector>

#include <functional>

/// topic → handler 绑定表；信息站 dispatch 的唯一业务入口。
class ROBOTMESSAGEBUS_API RobotMessageHandlerRegistry
{
public:
    using Handler = std::function<void(const RobotMessageEnvelope&, RobotServiceContext&)>;

    void bind(const QString& topicPattern, const QString& handlerId, Handler handler);
    void unbind(const QString& handlerId);

    void dispatch(const RobotMessageEnvelope& envelope, RobotServiceContext& context) const;

    QStringList handlerIdsForTopic(const QString& topic) const;
    QStringList registeredHandlerIds() const;
    QVector<QString> dispatchPatterns() const;

    template<typename T>
    void bindTyped(
        const QString& topicPattern,
        const QString& handlerId,
        std::function<void(const T&, RobotServiceContext&)> handler)
    {
        bind(topicPattern, handlerId, [handler = std::move(handler)](
                                          const RobotMessageEnvelope& envelope,
                                          RobotServiceContext& context) {
            T data;
            if (envelope.payload.tryGet(data))
            {
                handler(data, context);
            }
        });
    }

private:
    struct Binding
    {
        QString pattern;
        QString handlerId;
        Handler handler;
    };

    QVector<Binding> bindings_;
    QHash<QString, int> handlerIndexById_;
};

#endif
