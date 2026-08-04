#ifndef _ROBOTBACKEND_DEVICE_H_
#define _ROBOTBACKEND_DEVICE_H_
#include "RobotExport.h"

#include <QString>

enum class RobotDeviceType
{
    Unknown = 0,
    Arm
};

// 设备抽象基类：设备库中所有可管理设备的统一接口。
class ROBOTBACKEND_API RobotDevice
{
public:
    virtual ~RobotDevice() = default;

    virtual RobotDeviceType deviceType() const = 0;
    virtual QString deviceTypeLabel() const = 0;

    QString id() const { return id_; }
    QString name() const { return name_; }
    QString sourcePath() const { return sourcePath_; }

    void setId(const QString& id) { id_ = id; }
    void setName(const QString& name) { name_ = name; }
    void setSourcePath(const QString& path) { sourcePath_ = path; }

protected:
    QString id_;
    QString name_;
    QString sourcePath_;
};

QString ROBOTBACKEND_API robotDeviceTypeLabel(RobotDeviceType type);

#endif // _ROBOTBACKEND_DEVICE_H_
