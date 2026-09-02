#include "msg/RobotNngMessageTransport.h"

#include <QJsonDocument>
#include <QJsonParseError>

#include <chrono>

#include <nng/nng.h>
#include <nng/protocol/pubsub0/pub.h>
#include <nng/protocol/pubsub0/sub.h>

namespace
{
    // 收包超时：让接收线程有机会看到停止标志，而不是死等在 nng_recv 里�?
    constexpr nng_duration kRecvTimeoutMs = 200;
}

struct RobotNngMessageTransport::Impl
{
    nng_socket publisher{};
    nng_socket subscriber{};
    bool publisherOpen = false;
    bool subscriberOpen = false;
};

RobotNngMessageTransport::RobotNngMessageTransport(QString id, QObject* parent)
    : RobotMessageTransport(parent)
    , id_(std::move(id))
    , impl_(new Impl)
{
}

RobotNngMessageTransport::~RobotNngMessageTransport()
{
    close();
}

void RobotNngMessageTransport::setPublishAddress(const QString& address)
{
    publishAddress_ = address;
}

void RobotNngMessageTransport::setSubscribeAddresses(const QStringList& addresses)
{
    subscribeAddresses_ = addresses;
}

bool RobotNngMessageTransport::isOpen() const
{
    return impl_->publisherOpen || impl_->subscriberOpen;
}

bool RobotNngMessageTransport::open(QString* errorMessage)
{
    const auto fail = [errorMessage](const QString& message) {
        if (errorMessage)
        {
            *errorMessage = message;
        }
        return false;
    };

    if (isOpen())
    {
        return true;
    }
    if (publishAddress_.isEmpty() && subscribeAddresses_.isEmpty())
    {
        return fail(QStringLiteral("未配置发布地址与订阅地址"));
    }

    if (!publishAddress_.isEmpty())
    {
        int rv = nng_pub0_open(&impl_->publisher);
        if (rv != 0)
        {
            return fail(QStringLiteral("创建 pub 套接字失败：%1").arg(QString::fromUtf8(nng_strerror(rv))));
        }
        impl_->publisherOpen = true;
        rv = nng_listen(impl_->publisher, publishAddress_.toUtf8().constData(), nullptr, 0);
        if (rv != 0)
        {
            close();
            return fail(QStringLiteral("�?%1 上监听失败：%2")
                            .arg(publishAddress_, QString::fromUtf8(nng_strerror(rv))));
        }
    }

    if (!subscribeAddresses_.isEmpty())
    {
        int rv = nng_sub0_open(&impl_->subscriber);
        if (rv != 0)
        {
            close();
            return fail(QStringLiteral("创建 sub 套接字失败：%1").arg(QString::fromUtf8(nng_strerror(rv))));
        }
        impl_->subscriberOpen = true;
        // 订阅空前缀 = 全订阅。topic 过滤在桥接器的白名单里做，避免两处规则打架�?
        rv = nng_socket_set(impl_->subscriber, NNG_OPT_SUB_SUBSCRIBE, "", 0);
        if (rv != 0)
        {
            close();
            return fail(QStringLiteral("设置订阅前缀失败�?1").arg(QString::fromUtf8(nng_strerror(rv))));
        }
        nng_socket_set_ms(impl_->subscriber, NNG_OPT_RECVTIMEO, kRecvTimeoutMs);

        for (const QString& address : subscribeAddresses_)
        {
            // NNG_FLAG_NONBLOCK：对端还没起来也不报错，后台持续重试，因此启动顺序无关�?
            rv = nng_dial(
                impl_->subscriber,
                address.toUtf8().constData(),
                nullptr,
                NNG_FLAG_NONBLOCK);
            if (rv != 0)
            {
                close();
                return fail(QStringLiteral("连接 %1 失败�?2")
                                .arg(address, QString::fromUtf8(nng_strerror(rv))));
            }
        }

        running_ = true;
        receiveThread_ = std::thread([this]() { receiveLoop(); });
    }

    return true;
}

void RobotNngMessageTransport::close()
{
    running_ = false;
    if (receiveThread_.joinable())
    {
        receiveThread_.join();
    }
    if (impl_->subscriberOpen)
    {
        nng_close(impl_->subscriber);
        impl_->subscriberOpen = false;
    }
    if (impl_->publisherOpen)
    {
        nng_close(impl_->publisher);
        impl_->publisherOpen = false;
    }
}

bool RobotNngMessageTransport::send(const QJsonObject& envelopeJson)
{
    if (!impl_->publisherOpen)
    {
        return false;
    }

    const QByteArray payload = QJsonDocument(envelopeJson).toJson(QJsonDocument::Compact);
    // 非阻塞发送：pub 语义下没有订阅者就丢弃，绝不能让业务线程卡在网络上�?
    const int rv = nng_send(
        impl_->publisher,
        const_cast<char*>(payload.constData()),
        static_cast<size_t>(payload.size()),
        NNG_FLAG_NONBLOCK);
    if (rv != 0)
    {
        droppedCount_.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    return true;
}

void RobotNngMessageTransport::receiveLoop()
{
    int lastError = 0;
    while (running_.load(std::memory_order_acquire))
    {
        char* buffer = nullptr;
        size_t size = 0;
        const int rv = nng_recv(impl_->subscriber, &buffer, &size, NNG_FLAG_ALLOC);
        if (rv == NNG_ETIMEDOUT)
        {
            continue;
        }
        if (rv != 0)
        {
            if (running_.load(std::memory_order_acquire))
            {
                // 同一个错误可能每次收包都复现，只在错误码变化时报一次，否则日志会被刷爆�?
                if (rv != lastError)
                {
                    lastError = rv;
                    Q_EMIT transportError(
                        QStringLiteral("接收失败�?1").arg(QString::fromUtf8(nng_strerror(rv))));
                }
                // 退避一下，避免持续失败时空转吃满一个核�?
                std::this_thread::sleep_for(std::chrono::milliseconds(kRecvTimeoutMs));
            }
            continue;
        }
        lastError = 0;

        const QByteArray payload(buffer, static_cast<int>(size));
        nng_free(buffer, size);

        QJsonParseError parseError;
        const QJsonDocument document = QJsonDocument::fromJson(payload, &parseError);
        if (parseError.error != QJsonParseError::NoError || !document.isObject())
        {
            droppedCount_.fetch_add(1, std::memory_order_relaxed);
            continue;
        }
        // 跨线程发信号：Qt 按接收方线程排队，桥接器仍在自己的线程里处理�?
        Q_EMIT received(document.object());
    }
}
