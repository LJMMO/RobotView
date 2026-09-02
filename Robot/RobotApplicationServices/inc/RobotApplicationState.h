#ifndef _ROBOTAPPLICATIONSERVICES_APPLICATION_STATE_H_
#define _ROBOTAPPLICATIONSERVICES_APPLICATION_STATE_H_
#include "RobotExport.h"

#include "comm/RobotCommTypes.h"
#include "device/RobotDeviceRegistry.h"
#include "simulation/RobotArmFrameSet.h"
#include "simulation/RobotArmProgramSet.h"

#include <QHash>
#include <QString>

/// 文档级业务状态：设备注册表、程序集、坐标系、通信图。
class ROBOTAPPLICATIONSERVICES_API RobotApplicationState
{
public:
    RobotDeviceRegistry& deviceRegistry() { return deviceRegistry_; }
    const RobotDeviceRegistry& deviceRegistry() const { return deviceRegistry_; }

    RobotSignalGraph& signalGraph() { return signalGraph_; }
    const RobotSignalGraph& signalGraph() const { return signalGraph_; }

    QString activeArmId() const { return activeArmId_; }
    void setActiveArmId(const QString& armId) { activeArmId_ = armId; }

    RobotArmProgramSet programSet(const QString& armId) const;
    RobotArmProgramSet& programSetRef(const QString& armId);
    RobotArmFrameSet frameSet(const QString& armId) const;
    RobotArmFrameSet& frameSetRef(const QString& armId);

    void ensureArmData(const QString& armId);
    void removeArmData(const QString& armId);
    void clear();

private:
    RobotDeviceRegistry deviceRegistry_;
    RobotSignalGraph signalGraph_;
    QString activeArmId_;
    QHash<QString, RobotArmProgramSet> programSetsByArmId_;
    QHash<QString, RobotArmFrameSet> frameSetsByArmId_;
};

#endif
