#ifndef _ROBOTBACKEND_MESSAGE_MAILBOX_H_
#define _ROBOTBACKEND_MESSAGE_MAILBOX_H_
#include "RobotExport.h"

#include "msg/RobotMessageEnvelope.h"

#include <QObject>

#include <atomic>
#include <memory>

class RobotMessageBus;

// 单个消费者线程的收件箱�?
//
// 跨线程投递不允许「每条消息一�?Qt 事件」：Qt 事件队列没有容量上限，生产快于消�?
// 时会无限堆积直到撑爆内存。这里的形状是无锁队列存数据、队列由空转非空时才投一�?
// 唤醒事件、唤醒后一次取空，因此事件数量与消息数量解耦�?
class ROBOTMESSAGEBUS_API RobotMessageMailbox : public QObject
{
    Q_OBJECT

public:
    explicit RobotMessageMailbox(RobotMessageBus* bus);
    ~RobotMessageMailbox() override;

    /// 任意线程可调用�?
    void post(quint64 subscriptionId, const RobotMessageEnvelope& envelope);

    /// 总线先于收件箱销毁时切断反向指针，之后的 drain 静默丢弃�?
    void detachBus();

    /// 已入队但尚未消费的条数，用于观察背压�?
    int pendingCount() const;

    /// 累计消费条数与唤醒次数之比就是批量效率，1 说明退化成了每条一个事件�?
    quint64 consumedCount() const { return consumedCount_; }
    quint64 wakeupCount() const { return wakeupCount_; }

public slots:
    /// 只在本收件箱所属线程执行：一次取空�?
    void drain();

private:
    struct Impl;

    std::atomic<RobotMessageBus*> bus_{nullptr};
    std::unique_ptr<Impl> impl_;
    std::atomic<bool> wakeupPending_{false};
    std::atomic<int> pending_{0};
    quint64 consumedCount_ = 0;
    quint64 wakeupCount_ = 0;
};

#endif
