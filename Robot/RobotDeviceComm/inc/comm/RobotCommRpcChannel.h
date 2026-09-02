#ifndef _ROBOTDEVICECOMM_RPC_CHANNEL_H_
#define _ROBOTDEVICECOMM_RPC_CHANNEL_H_
#include "RobotExport.h"

#include <QByteArray>
#include <QString>

#include <memory>
#include <mutex>

// 网关 RPC 的客户端通道，基于 nng req0。
//
// 换掉原来手写的 QTcpSocket + waitForReadyRead + 换行分帧：req/rep 自带请求响应配对
// 与消息边界，重连由 nng 后台完成，因此不再需要 ensureRpcConnected 那套状态机。
// req0 严格交替收发，故内部加锁串行化，允许多线程调用。
class ROBOTDEVICECOMM_API RobotCommRpcChannel
{
public:
    RobotCommRpcChannel();
    ~RobotCommRpcChannel();

    RobotCommRpcChannel(const RobotCommRpcChannel&) = delete;
    RobotCommRpcChannel& operator=(const RobotCommRpcChannel&) = delete;

    void setUrl(const QString& url);
    QString url() const { return url_; }

    void setTimeoutMs(int timeoutMs);

    bool open(QString* errorMessage = nullptr);
    void close();
    bool isOpen() const;

    /// 同步请求。超时或连接失败返回 false。
    bool request(const QByteArray& payload, QByteArray* reply, QString* errorMessage = nullptr);

private:
    struct Impl;

    QString url_;
    int timeoutMs_ = 5000;
    std::unique_ptr<Impl> impl_;
    mutable std::mutex mutex_;
};

#endif // _ROBOTDEVICECOMM_RPC_CHANNEL_H_
