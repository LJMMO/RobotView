#include "comm/RobotCommRpcChannel.h"

#include <nng/nng.h>
#include <nng/protocol/reqrep0/req.h>

struct RobotCommRpcChannel::Impl
{
    nng_socket socket{};
    bool socketOpen = false;
};

RobotCommRpcChannel::RobotCommRpcChannel()
    : impl_(new Impl)
{
}

RobotCommRpcChannel::~RobotCommRpcChannel()
{
    close();
}

void RobotCommRpcChannel::setUrl(const QString& url)
{
    std::lock_guard<std::mutex> guard(mutex_);
    url_ = url;
}

void RobotCommRpcChannel::setTimeoutMs(int timeoutMs)
{
    std::lock_guard<std::mutex> guard(mutex_);
    timeoutMs_ = timeoutMs;
    if (impl_->socketOpen)
    {
        nng_socket_set_ms(impl_->socket, NNG_OPT_RECVTIMEO, timeoutMs_);
        nng_socket_set_ms(impl_->socket, NNG_OPT_SENDTIMEO, timeoutMs_);
    }
}

bool RobotCommRpcChannel::isOpen() const
{
    std::lock_guard<std::mutex> guard(mutex_);
    return impl_->socketOpen;
}

bool RobotCommRpcChannel::open(QString* errorMessage)
{
    std::lock_guard<std::mutex> guard(mutex_);
    if (impl_->socketOpen)
    {
        return true;
    }
    if (url_.isEmpty())
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("未配置 RPC 地址");
        }
        return false;
    }

    int rv = nng_req0_open(&impl_->socket);
    if (rv != 0)
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("创建 req 套接字失败：%1")
                                .arg(QString::fromUtf8(nng_strerror(rv)));
        }
        return false;
    }
    impl_->socketOpen = true;
    nng_socket_set_ms(impl_->socket, NNG_OPT_RECVTIMEO, timeoutMs_);
    nng_socket_set_ms(impl_->socket, NNG_OPT_SENDTIMEO, timeoutMs_);

    // NNG_FLAG_NONBLOCK：网关进程可能还在启动，后台持续重试即可，不阻塞调用方。
    rv = nng_dial(impl_->socket, url_.toUtf8().constData(), nullptr, NNG_FLAG_NONBLOCK);
    if (rv != 0)
    {
        nng_close(impl_->socket);
        impl_->socketOpen = false;
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("连接 %1 失败：%2")
                                .arg(url_, QString::fromUtf8(nng_strerror(rv)));
        }
        return false;
    }
    return true;
}

void RobotCommRpcChannel::close()
{
    std::lock_guard<std::mutex> guard(mutex_);
    if (impl_->socketOpen)
    {
        nng_close(impl_->socket);
        impl_->socketOpen = false;
    }
}

bool RobotCommRpcChannel::request(
    const QByteArray& payload,
    QByteArray* reply,
    QString* errorMessage)
{
    std::lock_guard<std::mutex> guard(mutex_);
    if (!impl_->socketOpen)
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("RPC 通道未打开");
        }
        return false;
    }

    int rv = nng_send(
        impl_->socket,
        const_cast<char*>(payload.constData()),
        static_cast<size_t>(payload.size()),
        0);
    if (rv != 0)
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("RPC 发送失败：%1").arg(QString::fromUtf8(nng_strerror(rv)));
        }
        return false;
    }

    char* buffer = nullptr;
    size_t size = 0;
    rv = nng_recv(impl_->socket, &buffer, &size, NNG_FLAG_ALLOC);
    if (rv != 0)
    {
        if (errorMessage)
        {
            *errorMessage = rv == NNG_ETIMEDOUT
                                ? QStringLiteral("RPC 响应超时")
                                : QStringLiteral("RPC 接收失败：%1")
                                      .arg(QString::fromUtf8(nng_strerror(rv)));
        }
        return false;
    }

    if (reply)
    {
        *reply = QByteArray(buffer, static_cast<int>(size));
    }
    nng_free(buffer, size);
    return true;
}
