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

enum class ROBOTDEVICECOMM_API RobotCommRunMode
{
    Simulate = 0,
    Shadow = 1,
    Live = 2
};

enum class ROBOTDEVICECOMM_API RobotCommRole
{
    Client = 0,
    Server = 1
};

enum class ROBOTDEVICECOMM_API RobotCommDataType
{
    Bool = 0,
    Int = 1
};

enum class ROBOTDEVICECOMM_API RobotCommModbusArea
{
    Auto = 0,
    Coil = 1,
    DiscreteInput = 2,
    HoldingRegister = 3,
    InputRegister = 4
};

enum class ROBOTDEVICECOMM_API RobotSignalDirection
{
    VirtualToPhysical = 0,
    PhysicalToVirtual = 1,
    Bidirectional = 2
};

enum class ROBOTDEVICECOMM_API RobotVirtualSignalOrigin
{
    Program = 0,
    Manual = 1
};

enum class ROBOTDEVICECOMM_API RobotVirtualSignalSyncMode
{
    Manual = 0,
    Auto = 1
};

struct ROBOTDEVICECOMM_API RobotCommSession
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

    QJsonObject toJson() const;
    static RobotCommSession fromJson(const QJsonObject& object);
};

struct ROBOTDEVICECOMM_API RobotPhysicalEndpoint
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

    QJsonObject toJson() const;
    static RobotPhysicalEndpoint fromJson(const QJsonObject& object);
};

struct ROBOTDEVICECOMM_API RobotVirtualSignal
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

    QJsonObject toJson() const;
    static RobotVirtualSignal fromJson(const QJsonObject& object);
};

struct ROBOTDEVICECOMM_API RobotSignalBinding
{
    QString id;
    QString sourceId;
    QString targetId;
    bool invert = false;

    QJsonObject toJson() const;
    static RobotSignalBinding fromJson(const QJsonObject& object);
};

struct ROBOTDEVICECOMM_API RobotSignalCanvasNodeLayout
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

QString ROBOTDEVICECOMM_API robotCommDataTypeToString(RobotCommDataType type);
RobotCommDataType ROBOTDEVICECOMM_API robotCommDataTypeFromString(const QString& text);
QString ROBOTDEVICECOMM_API robotCommModbusAreaToString(RobotCommModbusArea area);
RobotCommModbusArea ROBOTDEVICECOMM_API robotCommModbusAreaFromString(const QString& text);
QString ROBOTDEVICECOMM_API robotCommRoleToString(RobotCommRole role);
RobotCommRole ROBOTDEVICECOMM_API robotCommRoleFromString(const QString& text);
QString ROBOTDEVICECOMM_API robotVirtualSignalOriginToString(RobotVirtualSignalOrigin origin);
RobotVirtualSignalOrigin ROBOTDEVICECOMM_API robotVirtualSignalOriginFromString(const QString& text);
QString ROBOTDEVICECOMM_API robotVirtualSignalSyncModeToString(RobotVirtualSignalSyncMode mode);
RobotVirtualSignalSyncMode ROBOTDEVICECOMM_API robotVirtualSignalSyncModeFromString(const QString& text);

int ROBOTDEVICECOMM_API robotCommParseOffset(const QString& address);
int ROBOTDEVICECOMM_API robotCommRangeCount(const QString& startAddress, const QString& endAddress);
QString ROBOTDEVICECOMM_API robotCommFormatValue(const QVariant& value);
QVariant ROBOTDEVICECOMM_API robotCommFillValue(
    RobotCommDataType type,
    int quantity,
    const QVariant& scalar);
QVariant ROBOTDEVICECOMM_API robotCommParseJsonValue(const QJsonValue& json);

Q_DECLARE_METATYPE(RobotCommSession)
Q_DECLARE_METATYPE(RobotPhysicalEndpoint)
Q_DECLARE_METATYPE(RobotVirtualSignal)
Q_DECLARE_METATYPE(RobotSignalBinding)

#endif // _ROBOTDEVICECOMM_TYPES_H_
