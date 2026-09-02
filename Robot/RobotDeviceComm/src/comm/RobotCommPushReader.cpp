#include "comm/RobotCommPushReader.h"

#include "comm/RobotCommTypes.h"

#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonParseError>

#include <concurrentqueue/concurrentqueue.h>

#include <nng/nng.h>
#include <nng/protocol/pubsub0/sub.h>

#include <array>
#include <chrono>

namespace
{
    // 一次取空的分块大小，避免单批过大把消费线程占满一整帧。
    constexpr size_t kDrainChunk = 512;
    // 收包超时：让接收循环有机会看到停止标志，而不是死等在 nng_recv 里。
    constexpr nng_duration kRecvTimeoutMs = 200;
}

struct RobotCommPushReader::Impl
{
    struct Item
    {
        QString endpointId;
        QVariant value;
    };

    moodycamel::ConcurrentQueue<Item> queue;
    nng_socket socket{};
    bool socketOpen = false;
};

RobotCommPushReader::RobotCommPushReader(QObject* parent)
    : QObject(parent)
    , impl_(new Impl)
{
}

RobotCommPushReader::~RobotCommPushReader()
{
    stop();
}

bool RobotCommPushReader::start(const QString& url, QString* errorMessage)
{
    const auto fail = [errorMessage](const QString& message) {
        if (errorMessage)
        {
            *errorMessage = message;
        }
        return false;
    };

    if (running_.load(std::memory_order_acquire))
    {
        if (url == url_)
        {
            return true;
        }
        stop();
    }
    if (url.isEmpty())
    {
        return fail(QStringLiteral("未配置推送地址"));
    }

    int rv = nng_sub0_open(&impl_->socket);
    if (rv != 0)
    {
        return fail(QStringLiteral("创建 sub 套接字失败：%1").arg(QString::fromUtf8(nng_strerror(rv))));
    }
    impl_->socketOpen = true;

    // 订阅空前缀 = 全订阅，等价于旧协议里的通配订阅键。
    rv = nng_socket_set(impl_->socket, NNG_OPT_SUB_SUBSCRIBE, "", 0);
    if (rv != 0)
    {
        nng_close(impl_->socket);
        impl_->socketOpen = false;
        return fail(QStringLiteral("设置订阅前缀失败：%1").arg(QString::fromUtf8(nng_strerror(rv))));
    }
    nng_socket_set_ms(impl_->socket, NNG_OPT_RECVTIMEO, kRecvTimeoutMs);

    // NNG_FLAG_NONBLOCK：网关可能还没监听，后台持续重试，因此启动顺序无关。
    rv = nng_dial(impl_->socket, url.toUtf8().constData(), nullptr, NNG_FLAG_NONBLOCK);
    if (rv != 0)
    {
        nng_close(impl_->socket);
        impl_->socketOpen = false;
        return fail(QStringLiteral("连接 %1 失败：%2").arg(url, QString::fromUtf8(nng_strerror(rv))));
    }

    url_ = url;
    running_ = true;
    receiveThread_ = std::thread([this]() { receiveLoop(); });
    return true;
}

void RobotCommPushReader::stop()
{
    running_ = false;
    if (receiveThread_.joinable())
    {
        receiveThread_.join();
    }
    if (impl_->socketOpen)
    {
        nng_close(impl_->socket);
        impl_->socketOpen = false;
    }
}

void RobotCommPushReader::receiveLoop()
{
    int lastError = 0;
    while (running_.load(std::memory_order_acquire))
    {
        char* buffer = nullptr;
        size_t size = 0;
        const int rv = nng_recv(impl_->socket, &buffer, &size, NNG_FLAG_ALLOC);
        if (rv == NNG_ETIMEDOUT)
        {
            continue;
        }
        if (rv != 0)
        {
            if (running_.load(std::memory_order_acquire))
            {
                // 同一个错误可能每次收包都复现，只在错误码变化时报一次，否则日志会被刷爆。
                if (rv != lastError)
                {
                    lastError = rv;
                    Q_EMIT streamError(
                        QStringLiteral("推送流接收失败：%1").arg(QString::fromUtf8(nng_strerror(rv))));
                }
                // 退避一下，避免持续失败时空转吃满一个核。
                std::this_thread::sleep_for(std::chrono::milliseconds(kRecvTimeoutMs));
            }
            continue;
        }
        lastError = 0;

        const QByteArray frame(buffer, static_cast<int>(size));
        nng_free(buffer, size);
        handleFrame(frame);
    }
}

void RobotCommPushReader::handleFrame(const QByteArray& frame)
{
    QJsonParseError parseError;
    const QJsonDocument document = QJsonDocument::fromJson(frame, &parseError);
    if (parseError.error != QJsonParseError::NoError || !document.isObject())
    {
        return;
    }

    const QJsonObject object = document.object();
    const QJsonArray batch = object.value(QStringLiteral("batch")).toArray();
    if (!batch.isEmpty())
    {
        for (const QJsonValue& itemValue : batch)
        {
            if (!itemValue.isObject())
            {
                continue;
            }
            const QJsonObject item = itemValue.toObject();
            const QString endpointId = item.value(QStringLiteral("endpointId")).toString();
            if (endpointId.isEmpty())
            {
                continue;
            }
            enqueue(endpointId, robotCommParseJsonValue(item.value(QStringLiteral("value"))));
        }
        return;
    }

    const QString endpointId = object.value(QStringLiteral("endpointId")).toString();
    if (endpointId.isEmpty())
    {
        return;
    }
    enqueue(endpointId, robotCommParseJsonValue(object.value(QStringLiteral("value"))));
}

void RobotCommPushReader::enqueue(const QString& endpointId, const QVariant& value)
{
    Impl::Item item;
    item.endpointId = endpointId;
    item.value = value;
    impl_->queue.enqueue(std::move(item));
    pending_.fetch_add(1, std::memory_order_relaxed);

    if (!notifyPending_.exchange(true, std::memory_order_acq_rel))
    {
        Q_EMIT valuesReady();
    }
}

QHash<QString, QVariant> RobotCommPushReader::takeValues()
{
    // 先清标志再取空：清标志之后入队的点值会触发新的唤醒信号，不会被漏掉。
    notifyPending_.store(false, std::memory_order_release);

    QHash<QString, QVariant> values;
    std::array<Impl::Item, kDrainChunk> batch;
    while (true)
    {
        const size_t count = impl_->queue.try_dequeue_bulk(batch.begin(), batch.size());
        if (count == 0)
        {
            break;
        }
        pending_.fetch_sub(static_cast<int>(count), std::memory_order_relaxed);
        for (size_t index = 0; index < count; ++index)
        {
            // 同一 endpoint 在一批里重复出现时以最后一次为准：中间值对 UI 无意义。
            values.insert(batch[index].endpointId, batch[index].value);
            batch[index] = Impl::Item();
        }
        if (count < batch.size())
        {
            break;
        }
    }
    return values;
}

int RobotCommPushReader::pendingCount() const
{
    return pending_.load(std::memory_order_relaxed);
}
