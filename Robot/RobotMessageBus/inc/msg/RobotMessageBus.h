#ifndef _ROBOTBACKEND_MESSAGE_BUS_H_
#define _ROBOTBACKEND_MESSAGE_BUS_H_
#include "RobotExport.h"

#include "msg/RobotMessageEnvelope.h"

#include <QHash>
#include <QMutex>
#include <QObject>
#include <QString>
#include <QVector>

#include <functional>

class QThread;
class RobotMessageMailbox;

// 全局消息中转站�?
//
// 取代原先「功能模块两�?connect + 外壳集中接线」的星形枢纽：发布方只认 topic�?
// 订阅方只�?topic，双方互�?include。外壳退化为装配者，不再承载转发逻辑�?
//
// 线程模型：publish 可从任意线程调用。订阅者在自己的线程里被回�?—�?与发布方同线�?
// 的订阅者同步直调（保持迁移前的 Qt 直连时序），跨线程的订阅者经该线程的收件箱异�?
// 批量消费。因�?publish 返回时只保证同线程订阅者已处理完毕�?
class ROBOTMESSAGEBUS_API RobotMessageBus : public QObject
{
    Q_OBJECT

public:
    using Handler = std::function<void(const RobotMessageEnvelope&)>;
    using SubscriptionId = quint64;

    explicit RobotMessageBus(QObject* parent = nullptr);
    ~RobotMessageBus() override;

    /// 发布一条消息。总线负责补齐 seq �?tsUtcNs，调用方无需填写�?
    void publish(const RobotMessageEnvelope& envelope);
    void publish(const QString& topic, const QString& sourceModuleId, const RobotPropertyPayload& payload);

    /// 订阅。回调线程即调用本函数的线程，因此必须在订阅者自己的线程里订阅�?
    SubscriptionId subscribe(const QString& topicPattern, Handler handler);

    /// 类型化订阅：仅当载荷可转�?T 时才回调，取代原 RobotPropertyRouter::bind<T>�?
    template<typename T>
    SubscriptionId subscribeTyped(const QString& topicPattern, std::function<void(const T&)> handler)
    {
        return subscribe(topicPattern, [handler = std::move(handler)](const RobotMessageEnvelope& envelope) {
            T data;
            if (envelope.payload.tryGet(data))
            {
                handler(data);
            }
        });
    }

    void unsubscribe(SubscriptionId id);
    void clearSubscriptions();
    int subscriptionCount() const;

    /// 由收件箱在消费线程回调，非订阅者使用�?
    void deliverToSubscription(SubscriptionId id, const RobotMessageEnvelope& envelope);

    /// 各线程收件箱中积压的总条数，用于观察背压�?
    int pendingCrossThreadCount() const;

    /// topic 通配匹配：按 '/' 分段�?*' 匹配任意单段�?#' 匹配剩余全部段�?
    static bool topicMatches(const QString& pattern, const QString& topic);

signals:
    /// 所有已发布消息的旁路出口。阶�?3 的录制器挂在这里，不必侵入任何发布方�?
    void messagePublished(const RobotMessageEnvelope& envelope);

private:
    struct Subscription
    {
        SubscriptionId id = 0;
        QString pattern;
        Handler handler;
        QThread* thread = nullptr;
    };

    bool hasSubscription(SubscriptionId id) const;
    /// 调用时必须已持有 mutex_�?
    RobotMessageMailbox* mailboxForThreadLocked(QThread* thread);
    /// 订阅者线程退出后丢弃它的收件箱与订阅。在退出的那个线程里执行�?
    void discardMailboxForThread(QThread* thread);
    void destroyMailboxes();

    mutable QMutex mutex_;
    QVector<Subscription> subscriptions_;
    QHash<QThread*, RobotMessageMailbox*> mailboxes_;
    SubscriptionId nextSubscriptionId_ = 1;
    quint64 nextSeq_ = 1;
};

#endif
