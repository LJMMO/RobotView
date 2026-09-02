#ifndef _ROBOTBACKEND_PROPERTY_PAYLOAD_H_
#define _ROBOTBACKEND_PROPERTY_PAYLOAD_H_

#include <QMetaType>
#include <QString>
#include <QVariant>

#include <type_traits>

// 类型擦除的消息载荷：pageId 标识载荷种类，data_ 持有任意可拷贝的注册元类型�?
// 位于 RobotBackend 而非前端，使领域后端也能构造载荷并发布到消息总线�?
class RobotPropertyPayload
{
public:
    RobotPropertyPayload() = default;

    template<typename T>
    static RobotPropertyPayload make(const QString& pageId, const T& value)
    {
        static_assert(std::is_copy_constructible<T>::value, "payload data must be copy constructible");
        RobotPropertyPayload payload;
        payload.pageId_ = pageId;
        payload.data_ = QVariant::fromValue(value);
        return payload;
    }

    /// 由已解码�?QVariant 还原载荷。回放与跨进程反序列化时使用，业务代码请�?make�?
    static RobotPropertyPayload fromRaw(const QString& pageId, const QVariant& data)
    {
        RobotPropertyPayload payload;
        payload.pageId_ = pageId;
        payload.data_ = data;
        return payload;
    }

    const QString& pageId() const { return pageId_; }
    bool isNull() const { return pageId_.isEmpty(); }

    template<typename T>
    bool canGet() const
    {
        return data_.canConvert<T>();
    }

    template<typename T>
    T value() const
    {
        return data_.value<T>();
    }

    template<typename T>
    bool tryGet(T& out) const
    {
        if (!canGet<T>())
        {
            return false;
        }
        out = data_.value<T>();
        return true;
    }

    /// 阶段 3 录制与阶�?5 跨进程需要把载荷落地，此处暴露原�?QVariant 供序列化器使用�?
    const QVariant& rawData() const { return data_; }

private:
    QString pageId_;
    QVariant data_;
};

Q_DECLARE_METATYPE(RobotPropertyPayload)

#endif
