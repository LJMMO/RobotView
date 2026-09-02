#ifndef _ROBOTBACKEND_MESSAGE_ENVELOPE_H_
#define _ROBOTBACKEND_MESSAGE_ENVELOPE_H_

#include "msg/RobotPropertyPayload.h"

#include <QMetaType>
#include <QString>

// 总线消息信封�?
//
// topic 之外的四个字段是阶段 3（录制回放）与阶�?5（跨进程 / 远程）的前置�?
// 即使当前进程内传输并不读取它们，也必须随消息一起流转，否则事后无法补录�?
// 也无法在跨进程时检测丢包与乱序�?
struct RobotMessageEnvelope
{
    /// 分层寻址，形�?"device/arm/{armId}/updated"�?
    QString topic;
    /// 由总线在发布时分配的单调序号，用于检测丢包与乱序�?
    quint64 seq = 0;
    /// UTC 纪元起的纳秒时间戳，回放的定时基准�?
    qint64 tsUtcNs = 0;
    /// 发布方模块标识，用于审计与防回环�?
    QString sourceModuleId;
    /// 载荷结构版本，保证旧录制文件能被新版本读取�?
    quint16 schemaVersion = 1;
    RobotPropertyPayload payload;

    bool isNull() const { return topic.isEmpty(); }
};

Q_DECLARE_METATYPE(RobotMessageEnvelope)

#endif
