#include "msg/RobotMessageBus.h"

#include "msg/RobotMessageMailbox.h"

#include <QMutexLocker>
#include <QStringList>
#include <QThread>

#include <chrono>

namespace
{
    qint64 currentUtcNanoseconds()
    {
        using namespace std::chrono;
        return static_cast<qint64>(
            duration_cast<nanoseconds>(system_clock::now().time_since_epoch()).count());
    }

    void registerMessageMetaTypes()
    {
        static const bool registered = []() {
            qRegisterMetaType<RobotPropertyPayload>("RobotPropertyPayload");
            qRegisterMetaType<RobotMessageEnvelope>("RobotMessageEnvelope");
            return true;
        }();
        Q_UNUSED(registered);
    }
}

RobotMessageBus::RobotMessageBus(QObject* parent)
    : QObject(parent)
{
    // 就地注册而非依赖前端初始化顺序：跨线程投递与录制都要求信封在任何总线实例
    // 存在时就已是可用元类型�?
    registerMessageMetaTypes();
}

RobotMessageBus::~RobotMessageBus()
{
    destroyMailboxes();
}

void RobotMessageBus::publish(const RobotMessageEnvelope& envelope)
{
    if (envelope.topic.isEmpty())
    {
        return;
    }

    QThread* const publisherThread = QThread::currentThread();

    RobotMessageEnvelope sealed = envelope;
    QVector<Subscription> sameThread;
    {
        QMutexLocker locker(&mutex_);
        sealed.seq = nextSeq_++;
        if (sealed.tsUtcNs == 0)
        {
            sealed.tsUtcNs = currentUtcNanoseconds();
        }

        for (const Subscription& subscription : subscriptions_)
        {
            if (!subscription.handler || !topicMatches(subscription.pattern, sealed.topic))
            {
                continue;
            }
            if (subscription.thread == publisherThread)
            {
                sameThread.append(subscription);
                continue;
            }
            // 跨线程投递在锁内完成：收件箱的回收也要拿同一把锁，因此订阅者线程正�?
            // 在此刻退出时指针也不会失效。入队是无锁的，唤醒最多投一个事件，锁的
            // 持有时间与订阅数同阶，不构成瓶颈�?
            if (RobotMessageMailbox* mailbox = mailboxes_.value(subscription.thread, nullptr))
            {
                mailbox->post(subscription.id, sealed);
            }
        }
    }

    // 旁路出口在锁外发：录制器可能挂在别的线程，且它自己也可能回头查询总线�?
    Q_EMIT messagePublished(sealed);

    for (const Subscription& subscription : sameThread)
    {
        // 前一个订阅者可能已把它退订，逐个复核存活�?
        if (!hasSubscription(subscription.id))
        {
            continue;
        }
        subscription.handler(sealed);
    }
}

void RobotMessageBus::publish(
    const QString& topic,
    const QString& sourceModuleId,
    const RobotPropertyPayload& payload)
{
    RobotMessageEnvelope envelope;
    envelope.topic = topic;
    envelope.sourceModuleId = sourceModuleId;
    envelope.payload = payload;
    publish(envelope);
}

RobotMessageBus::SubscriptionId RobotMessageBus::subscribe(const QString& topicPattern, Handler handler)
{
    if (topicPattern.isEmpty() || !handler)
    {
        return 0;
    }

    QMutexLocker locker(&mutex_);
    Subscription subscription;
    subscription.id = nextSubscriptionId_++;
    subscription.pattern = topicPattern;
    subscription.handler = std::move(handler);
    subscription.thread = QThread::currentThread();
    // 收件箱在订阅者线程里创建，天然获得正确的线程亲和，无需 moveToThread�?
    mailboxForThreadLocked(subscription.thread);
    subscriptions_.append(subscription);
    return subscription.id;
}

void RobotMessageBus::unsubscribe(SubscriptionId id)
{
    if (id == 0)
    {
        return;
    }
    QMutexLocker locker(&mutex_);
    for (int index = 0; index < subscriptions_.size(); ++index)
    {
        if (subscriptions_.at(index).id == id)
        {
            subscriptions_.remove(index);
            return;
        }
    }
}

void RobotMessageBus::clearSubscriptions()
{
    QMutexLocker locker(&mutex_);
    subscriptions_.clear();
}

int RobotMessageBus::subscriptionCount() const
{
    QMutexLocker locker(&mutex_);
    return subscriptions_.size();
}

bool RobotMessageBus::hasSubscription(SubscriptionId id) const
{
    QMutexLocker locker(&mutex_);
    for (const Subscription& subscription : subscriptions_)
    {
        if (subscription.id == id)
        {
            return true;
        }
    }
    return false;
}

void RobotMessageBus::deliverToSubscription(SubscriptionId id, const RobotMessageEnvelope& envelope)
{
    Handler handler;
    {
        QMutexLocker locker(&mutex_);
        for (const Subscription& subscription : subscriptions_)
        {
            if (subscription.id == id)
            {
                handler = subscription.handler;
                break;
            }
        }
    }
    // 消息在队列里排队期间订阅可能已被撤销，此时静默丢弃�?
    if (handler)
    {
        handler(envelope);
    }
}

int RobotMessageBus::pendingCrossThreadCount() const
{
    QMutexLocker locker(&mutex_);
    int total = 0;
    for (RobotMessageMailbox* mailbox : mailboxes_)
    {
        if (mailbox)
        {
            total += mailbox->pendingCount();
        }
    }
    return total;
}

RobotMessageMailbox* RobotMessageBus::mailboxForThreadLocked(QThread* thread)
{
    if (!thread)
    {
        return nullptr;
    }
    const auto it = mailboxes_.constFind(thread);
    if (it != mailboxes_.constEnd())
    {
        return it.value();
    }

    auto* mailbox = new RobotMessageMailbox(this);
    mailboxes_.insert(thread, mailbox);

    // 线程退出后收件箱不能留在表里：它的事件循环已经停了，之后投进去的消息永远不�?
    // 被消费，deleteLater 也永远不会执行。finished 在退出的那个线程自己的上下文里发
    // 出，所以这里可以直接销毁，不必再跨线程排队�?
    QObject::connect(
        thread,
        &QThread::finished,
        mailbox,
        [this, thread]() { discardMailboxForThread(thread); },
        Qt::DirectConnection);
    // 线程对象没跑起来就被销毁时不会�?finished，补一条兜底，避免留下悬空 key�?
    QObject::connect(
        thread,
        &QObject::destroyed,
        mailbox,
        [this, thread]() { discardMailboxForThread(thread); },
        Qt::DirectConnection);

    return mailbox;
}

void RobotMessageBus::discardMailboxForThread(QThread* thread)
{
    RobotMessageMailbox* mailbox = nullptr;
    {
        QMutexLocker locker(&mutex_);
        mailbox = mailboxes_.take(thread);
        for (int index = subscriptions_.size() - 1; index >= 0; --index)
        {
            if (subscriptions_.at(index).thread == thread)
            {
                subscriptions_.remove(index);
            }
        }
    }
    delete mailbox;
}

void RobotMessageBus::destroyMailboxes()
{
    QHash<QThread*, RobotMessageMailbox*> mailboxes;
    {
        QMutexLocker locker(&mutex_);
        mailboxes = mailboxes_;
        mailboxes_.clear();
        subscriptions_.clear();
    }

    for (RobotMessageMailbox* mailbox : mailboxes)
    {
        if (!mailbox)
        {
            continue;
        }
        // 总线先走一步时必须切断反向指针：deleteLater 的收件箱可能在之后才被消费线�?
        // 处理，那�?bus_ 已经是悬空指针�?
        mailbox->detachBus();

        QThread* const owner = mailbox->thread();
        if (!owner || owner == QThread::currentThread() || owner->isFinished())
        {
            delete mailbox;
        }
        else
        {
            mailbox->deleteLater();
        }
    }
}

bool RobotMessageBus::topicMatches(const QString& pattern, const QString& topic)
{
    if (pattern.isEmpty() || topic.isEmpty())
    {
        return false;
    }
    if (pattern == QLatin1String("#"))
    {
        return true;
    }

    const QStringList patternParts = pattern.split(QLatin1Char('/'));
    const QStringList topicParts = topic.split(QLatin1Char('/'));

    int index = 0;
    for (; index < patternParts.size(); ++index)
    {
        const QString& patternPart = patternParts.at(index);
        if (patternPart == QLatin1String("#"))
        {
            return true;
        }
        if (index >= topicParts.size())
        {
            return false;
        }
        if (patternPart == QLatin1String("*"))
        {
            continue;
        }
        if (patternPart != topicParts.at(index))
        {
            return false;
        }
    }

    return index == topicParts.size();
}
