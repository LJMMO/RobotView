#ifndef _ROBOTDEVICECOMM_PUSH_READER_H_
#define _ROBOTDEVICECOMM_PUSH_READER_H_
#include "RobotExport.h"

#include <QHash>
#include <QObject>
#include <QString>
#include <QVariant>

#include <atomic>
#include <memory>
#include <thread>

// 网关点值推送的接收端，基于 nng sub0，跑在自己的 worker 线程。
//
// 两处改动叠在一起：
// 其一，socket 读取与 JSON 解析搬离 GUI 线程。原实现把 readyRead 挂在 GUI 线程，
// 约 10³ 条/秒的点值解析跟 OSG 绘制、Widget 布局抢同一个线程。
// 其二，传输从手写 TCP + 换行分帧换成 nng pub/sub，订阅者管理、消息边界与断连重试
// 都由库负责。
//
// 与消费线程的交接：无锁队列存数据 + 队列由空转非空时才发一个唤醒信号 + 消费方一次
// 取空。绝不做「每个点值一个 Qt 信号」，否则 Qt 事件队列会在生产快于消费时无上限堆积。
class ROBOTDEVICECOMM_API RobotCommPushReader : public QObject
{
    Q_OBJECT

public:
    explicit RobotCommPushReader(QObject* parent = nullptr);
    ~RobotCommPushReader() override;

    /// 启动订阅。重复调用无害；地址变化时会先停再起。
    bool start(const QString& url, QString* errorMessage = nullptr);
    void stop();
    bool isRunning() const { return running_.load(std::memory_order_acquire); }
    QString url() const { return url_; }

    /// 消费线程调用：一次取空，返回本批点值。同一 endpoint 在批内以最后一次为准。
    QHash<QString, QVariant> takeValues();

    /// 已入队但尚未消费的条数，用于观察背压。
    int pendingCount() const;

signals:
    /// 单个唤醒信号，不携带数据；消费方收到后调用 takeValues。
    void valuesReady();
    void streamError(const QString& message);

private:
    struct Impl;

    void receiveLoop();
    void handleFrame(const QByteArray& frame);
    void enqueue(const QString& endpointId, const QVariant& value);

    QString url_;
    std::unique_ptr<Impl> impl_;
    std::thread receiveThread_;
    std::atomic<bool> running_{false};
    std::atomic<bool> notifyPending_{false};
    std::atomic<int> pending_{0};
};

#endif // _ROBOTDEVICECOMM_PUSH_READER_H_
