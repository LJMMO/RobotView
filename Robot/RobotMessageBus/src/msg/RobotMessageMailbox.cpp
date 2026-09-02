#include "msg/RobotMessageMailbox.h"

#include "msg/RobotMessageBus.h"

#include <QMetaObject>

#include <concurrentqueue/concurrentqueue.h>

#include <array>

namespace
{
    // 一次唤醒最多取这么多条，避免单批过大把 GUI 线程占满一整帧�?
    constexpr size_t kDrainChunk = 256;
}

struct RobotMessageMailbox::Impl
{
    struct Item
    {
        quint64 subscriptionId = 0;
        RobotMessageEnvelope envelope;
    };

    moodycamel::ConcurrentQueue<Item> queue;
};

RobotMessageMailbox::RobotMessageMailbox(RobotMessageBus* bus)
    : bus_(bus)
    , impl_(new Impl)
{
}

RobotMessageMailbox::~RobotMessageMailbox() = default;

void RobotMessageMailbox::detachBus()
{
    bus_.store(nullptr, std::memory_order_release);
}

void RobotMessageMailbox::post(quint64 subscriptionId, const RobotMessageEnvelope& envelope)
{
    Impl::Item item;
    item.subscriptionId = subscriptionId;
    item.envelope = envelope;
    impl_->queue.enqueue(std::move(item));
    pending_.fetch_add(1, std::memory_order_relaxed);

    // 唤醒事件只在「无待处理唤醒」时投一个，之后的消息搭同一�?drain 的便车�?
    if (!wakeupPending_.exchange(true, std::memory_order_acq_rel))
    {
        QMetaObject::invokeMethod(this, "drain", Qt::QueuedConnection);
    }
}

int RobotMessageMailbox::pendingCount() const
{
    return pending_.load(std::memory_order_relaxed);
}

void RobotMessageMailbox::drain()
{
    ++wakeupCount_;
    // 先清标志再取空：清标志之后入队的消息会投新的唤醒事件，不会被漏掉�?
    wakeupPending_.store(false, std::memory_order_release);

    std::array<Impl::Item, kDrainChunk> batch;
    while (true)
    {
        const size_t count = impl_->queue.try_dequeue_bulk(batch.begin(), batch.size());
        if (count == 0)
        {
            break;
        }
        pending_.fetch_sub(static_cast<int>(count), std::memory_order_relaxed);
        consumedCount_ += count;
        RobotMessageBus* const bus = bus_.load(std::memory_order_acquire);
        for (size_t index = 0; index < count; ++index)
        {
            if (bus)
            {
                bus->deliverToSubscription(batch[index].subscriptionId, batch[index].envelope);
            }
            batch[index] = Impl::Item();
        }
        if (count < batch.size())
        {
            break;
        }
    }
}
