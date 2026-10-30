#ifndef _ROBOTDEVICECOMM_TYPES_H_
#define _ROBOTDEVICECOMM_TYPES_H_
#include "RobotExport.h"

#include <QJsonObject>
#include <QJsonValue>
#include <QMetaType>
#include <QPointF>
#include <QString>
#include <QVariant>
#include <QVector>

#if defined(Server)
#undef Server
#endif
#if defined(Client)
#undef Client
#endif
#if defined(Auto)
#undef Auto
#endif
#if defined(Manual)
#undef Manual
#endif

enum class RobotCommRunMode
{
    Simulate = 0,
    Shadow = 1,
    Live = 2
};

enum class RobotCommRole
{
    Client = 0,
    Server = 1
};

enum class RobotCommDataType
{
    Bool = 0,
    Int = 1
};

enum class RobotCommModbusArea
{
    Auto = 0,
    Coil = 1,
    DiscreteInput = 2,
    HoldingRegister = 3,
    InputRegister = 4
};

enum class RobotSignalDirection
{
    VirtualToPhysical = 0,
    PhysicalToVirtual = 1,
    Bidirectional = 2
};

enum class RobotVirtualSignalOrigin
{
    Program = 0,
    Manual = 1
};

enum class RobotVirtualSignalSyncMode
{
    Manual = 0,
    Auto = 1
};

struct RobotCommSession
{
    QString id;
    QString name;
    QString driver;
    RobotCommRole role = RobotCommRole::Client;
    QString host;
    int port = 502;
    int unitId = 1;
    QString plcType = QStringLiteral("S1200");
    bool enabled = true;

    ROBOTDEVICECOMM_API QJsonObject toJson() const;
    ROBOTDEVICECOMM_API static RobotCommSession fromJson(const QJsonObject& object);
};

struct RobotPhysicalEndpoint
{
    QString id;
    QString sessionId;
    QString name;
    QString address;
    QString addressEnd;
    RobotCommDataType dataType = RobotCommDataType::Int;
    RobotCommModbusArea modbusArea = RobotCommModbusArea::Auto;
    int pollMs = 100;
    QString pushKey;

    int quantity() const;
    bool isBatch() const;

    ROBOTDEVICECOMM_API QJsonObject toJson() const;
    ROBOTDEVICECOMM_API static RobotPhysicalEndpoint fromJson(const QJsonObject& object);
};

struct RobotVirtualSignal
{
    QString id;
    QString name;
    QString armId;
    QString sourceRef;
    RobotVirtualSignalOrigin origin = RobotVirtualSignalOrigin::Program;
    RobotVirtualSignalSyncMode syncMode = RobotVirtualSignalSyncMode::Manual;
    RobotCommDataType dataType = RobotCommDataType::Bool;
    QString address;
    QString addressEnd;
    QString description;

    int quantity() const;
    bool isBatch() const;

    ROBOTDEVICECOMM_API QJsonObject toJson() const;
    ROBOTDEVICECOMM_API static RobotVirtualSignal fromJson(const QJsonObject& object);
};

struct RobotSignalBinding
{
    QString id;
    QString sourceId;
    QString targetId;
    bool invert = false;

    ROBOTDEVICECOMM_API QJsonObject toJson() const;
    ROBOTDEVICECOMM_API static RobotSignalBinding fromJson(const QJsonObject& object);
};

struct RobotSignalCanvasNodeLayout
{
    QString objectId;
    QString kind;
    QPointF position;

    QJsonObject toJson() const;
    static RobotSignalCanvasNodeLayout fromJson(const QJsonObject& object);
};

class ROBOTDEVICECOMM_API RobotSignalGraph
{
public:
    RobotCommRunMode runMode = RobotCommRunMode::Simulate;
    QVector<RobotCommSession> sessions;
    QVector<RobotPhysicalEndpoint> endpoints;
    QVector<RobotVirtualSignal> virtualSignals;
    QVector<RobotSignalBinding> bindings;
    QVector<RobotSignalCanvasNodeLayout> canvasLayout;

    QJsonObject toJson() const;
    static RobotSignalGraph fromJson(const QJsonObject& object);

    const RobotCommSession* findSession(const QString& id) const;
    const RobotPhysicalEndpoint* findEndpoint(const QString& id) const;
    const RobotVirtualSignal* findVirtualSignal(const QString& id) const;
    const RobotVirtualSignal* findVirtualByName(const QString& name) const;
    const RobotVirtualSignal* findVirtualByArmAndName(const QString& armId, const QString& name) const;
    const RobotSignalBinding* findBindingForVirtual(const QString& virtualId) const;
    const RobotSignalBinding* findBindingTo(const QString& targetId) const;
    const RobotSignalBinding* findBinding(const QString& bindingId) const;
    QString objectDisplayName(const QString& objectId) const;
};

ROBOTDEVICECOMM_API QString robotCommDataTypeToString(RobotCommDataType type);
ROBOTDEVICECOMM_API RobotCommDataType robotCommDataTypeFromString(const QString& text);
ROBOTDEVICECOMM_API QString robotCommModbusAreaToString(RobotCommModbusArea area);
ROBOTDEVICECOMM_API RobotCommModbusArea robotCommModbusAreaFromString(const QString& text);
ROBOTDEVICECOMM_API QString robotCommRoleToString(RobotCommRole role);
ROBOTDEVICECOMM_API RobotCommRole robotCommRoleFromString(const QString& text);
ROBOTDEVICECOMM_API QString robotVirtualSignalOriginToString(RobotVirtualSignalOrigin origin);
ROBOTDEVICECOMM_API RobotVirtualSignalOrigin robotVirtualSignalOriginFromString(const QString& text);
ROBOTDEVICECOMM_API QString robotVirtualSignalSyncModeToString(RobotVirtualSignalSyncMode mode);
ROBOTDEVICECOMM_API RobotVirtualSignalSyncMode robotVirtualSignalSyncModeFromString(const QString& text);

ROBOTDEVICECOMM_API int robotCommParseOffset(const QString& address);
ROBOTDEVICECOMM_API int robotCommRangeCount(const QString& startAddress, const QString& endAddress);
ROBOTDEVICECOMM_API QString robotCommFormatValue(const QVariant& value);
ROBOTDEVICECOMM_API QVariant robotCommFillValue(
    RobotCommDataType type,
    int quantity,
    const QVariant& scalar);
ROBOTDEVICECOMM_API QVariant robotCommParseJsonValue(const QJsonValue& json);

inline int RobotPhysicalEndpoint::quantity() const
{
    return robotCommRangeCount(address, addressEnd);
}

inline bool RobotPhysicalEndpoint::isBatch() const
{
    return quantity() > 1;
}

inline int RobotVirtualSignal::quantity() const
{
    return robotCommRangeCount(address, addressEnd);
}

inline bool RobotVirtualSignal::isBatch() const
{
    return quantity() > 1;
}

Q_DECLARE_METATYPE(RobotCommSession)
Q_DECLARE_METATYPE(RobotPhysicalEndpoint)
Q_DECLARE_METATYPE(RobotVirtualSignal)
Q_DECLARE_METATYPE(RobotSignalBinding)

#endif // _ROBOTDEVICECOMM_TYPES_H_
