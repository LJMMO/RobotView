#ifndef _ROBOTVIEW_PROPERTY_ROUTER_H_
#define _ROBOTVIEW_PROPERTY_ROUTER_H_

#include "ui/RobotPropertyPayload.h"

#include <QHash>
#include <QObject>
#include <QString>

#include <functional>

class RobotPropertyRouter : public QObject
{
    Q_OBJECT

public:
    explicit RobotPropertyRouter(QObject* parent = nullptr);

    template<typename T>
    void bind(const QString& pageId, std::function<void(const T&)> handler)
    {
        committedHandlers_.insert(
            pageId,
            [pageId, handler = std::move(handler)](const RobotPropertyPayload& payload) {
                T data;
                if (payload.pageId() == pageId && payload.tryGet(data))
                {
                    handler(data);
                }
            });
    }

    template<typename T>
    void bindPreview(const QString& pageId, std::function<void(const T&)> handler)
    {
        previewHandlers_.insert(
            pageId,
            [pageId, handler = std::move(handler)](const RobotPropertyPayload& payload) {
                T data;
                if (payload.pageId() == pageId && payload.tryGet(data))
                {
                    handler(data);
                }
            });
    }

public slots:
    void dispatchCommitted(const RobotPropertyPayload& payload);
    void dispatchPreview(const RobotPropertyPayload& payload);

private:
    QHash<QString, std::function<void(const RobotPropertyPayload&)>> committedHandlers_;
    QHash<QString, std::function<void(const RobotPropertyPayload&)>> previewHandlers_;
};

#endif
