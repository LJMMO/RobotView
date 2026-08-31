#ifndef _ROBOTFRONTENDBASE_PROPERTY_PAYLOAD_H_
#define _ROBOTFRONTENDBASE_PROPERTY_PAYLOAD_H_

#include <QMetaType>
#include <QString>
#include <QVariant>

#include <type_traits>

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

private:
    QString pageId_;
    QVariant data_;
};

Q_DECLARE_METATYPE(RobotPropertyPayload)

#endif
