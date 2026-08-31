#include "comm/RobotCommTypes.h"

#include <QJsonArray>

namespace
{
    template <typename T>
    QVector<T> vectorFromJsonArray(const QJsonArray& array, T (*fromJson)(const QJsonObject&))
    {
        QVector<T> values;
        values.reserve(array.size());
        for (const QJsonValue& value : array)
        {
            if (!value.isObject())
            {
                continue;
            }
            values.push_back(fromJson(value.toObject()));
        }
        return values;
    }

    template <typename T>
    QJsonArray vectorToJsonArray(const QVector<T>& values, QJsonObject (T::*toJson)() const)
    {
        QJsonArray array;
        for (const T& value : values)
        {
            array.append((value.*toJson)());
        }
        return array;
    }
}

QJsonObject RobotCommSession::toJson() const
{
    QJsonObject object;
    object.insert(QStringLiteral("id"), id);
    object.insert(QStringLiteral("name"), name);
    object.insert(QStringLiteral("driver"), driver);
    object.insert(QStringLiteral("role"), robotCommRoleToString(role));
    object.insert(QStringLiteral("host"), host);
    object.insert(QStringLiteral("port"), port);
    object.insert(QStringLiteral("unitId"), unitId);
    object.insert(QStringLiteral("plcType"), plcType);
    object.insert(QStringLiteral("enabled"), enabled);
    return object;
}

RobotCommSession RobotCommSession::fromJson(const QJsonObject& object)
{
    RobotCommSession session;
    session.id = object.value(QStringLiteral("id")).toString();
    session.name = object.value(QStringLiteral("name")).toString();
    session.driver = object.value(QStringLiteral("driver")).toString();
    session.role = robotCommRoleFromString(object.value(QStringLiteral("role")).toString());
    session.host = object.value(QStringLiteral("host")).toString();
    session.port = object.value(QStringLiteral("port")).toInt(502);
    session.unitId = object.value(QStringLiteral("unitId")).toInt(1);
    session.plcType = object.value(QStringLiteral("plcType")).toString(QStringLiteral("S1200"));
    session.enabled = object.value(QStringLiteral("enabled")).toBool(true);
    return session;
}

QJsonObject RobotPhysicalEndpoint::toJson() const
{
    QJsonObject object;
    object.insert(QStringLiteral("id"), id);
    object.insert(QStringLiteral("sessionId"), sessionId);
    object.insert(QStringLiteral("name"), name);
    object.insert(QStringLiteral("address"), address);
    object.insert(QStringLiteral("addressEnd"), addressEnd);
    object.insert(QStringLiteral("dataType"), robotCommDataTypeToString(dataType));
    object.insert(QStringLiteral("modbusArea"), robotCommModbusAreaToString(modbusArea));
    object.insert(QStringLiteral("pollMs"), pollMs);
    object.insert(QStringLiteral("pushKey"), pushKey.isEmpty() ? id : pushKey);
    return object;
}

RobotPhysicalEndpoint RobotPhysicalEndpoint::fromJson(const QJsonObject& object)
{
    RobotPhysicalEndpoint endpoint;
    endpoint.id = object.value(QStringLiteral("id")).toString();
    endpoint.sessionId = object.value(QStringLiteral("sessionId")).toString();
    endpoint.name = object.value(QStringLiteral("name")).toString();
    endpoint.address = object.value(QStringLiteral("address")).toString();
    endpoint.addressEnd = object.value(QStringLiteral("addressEnd")).toString();
    endpoint.dataType = robotCommDataTypeFromString(object.value(QStringLiteral("dataType")).toString());
    endpoint.modbusArea = robotCommModbusAreaFromString(
        object.value(QStringLiteral("modbusArea")).toString());
    endpoint.pollMs = object.value(QStringLiteral("pollMs")).toInt(100);
    endpoint.pushKey = object.value(QStringLiteral("pushKey")).toString();
    if (endpoint.pushKey.isEmpty())
    {
        endpoint.pushKey = endpoint.id;
    }
    return endpoint;
}

QJsonObject RobotVirtualSignal::toJson() const
{
    QJsonObject object;
    object.insert(QStringLiteral("id"), id);
    object.insert(QStringLiteral("name"), name);
    object.insert(QStringLiteral("armId"), armId);
    object.insert(QStringLiteral("sourceRef"), sourceRef);
    object.insert(QStringLiteral("origin"), robotVirtualSignalOriginToString(origin));
    object.insert(QStringLiteral("syncMode"), robotVirtualSignalSyncModeToString(syncMode));
    object.insert(QStringLiteral("dataType"), robotCommDataTypeToString(dataType));
    object.insert(QStringLiteral("address"), address);
    object.insert(QStringLiteral("addressEnd"), addressEnd);
    object.insert(QStringLiteral("description"), description);
    return object;
}

RobotVirtualSignal RobotVirtualSignal::fromJson(const QJsonObject& object)
{
    RobotVirtualSignal signal;
    signal.id = object.value(QStringLiteral("id")).toString();
    signal.name = object.value(QStringLiteral("name")).toString();
    signal.armId = object.value(QStringLiteral("armId")).toString();
    signal.sourceRef = object.value(QStringLiteral("sourceRef")).toString();
    signal.origin = robotVirtualSignalOriginFromString(object.value(QStringLiteral("origin")).toString());
    if (object.contains(QStringLiteral("syncMode")))
    {
        signal.syncMode = robotVirtualSignalSyncModeFromString(object.value(QStringLiteral("syncMode")).toString());
    }
    else
    {
        signal.syncMode = signal.origin == RobotVirtualSignalOrigin::Program
                              ? RobotVirtualSignalSyncMode::Auto
                              : RobotVirtualSignalSyncMode::Manual;
    }
    signal.dataType = robotCommDataTypeFromString(object.value(QStringLiteral("dataType")).toString(QStringLiteral("bool")));
    signal.address = object.value(QStringLiteral("address")).toString();
    signal.addressEnd = object.value(QStringLiteral("addressEnd")).toString();
    signal.description = object.value(QStringLiteral("description")).toString();
    return signal;
}

QJsonObject RobotSignalBinding::toJson() const
{
    QJsonObject object;
    object.insert(QStringLiteral("id"), id);
    object.insert(QStringLiteral("sourceId"), sourceId);
    object.insert(QStringLiteral("targetId"), targetId);
    object.insert(QStringLiteral("invert"), invert);
    return object;
}

RobotSignalBinding RobotSignalBinding::fromJson(const QJsonObject& object)
{
    RobotSignalBinding binding;
    binding.id = object.value(QStringLiteral("id")).toString();
    binding.sourceId = object.value(QStringLiteral("sourceId")).toString();
    binding.targetId = object.value(QStringLiteral("targetId")).toString();
    binding.invert = object.value(QStringLiteral("invert")).toBool(false);

    if (binding.sourceId.isEmpty() || binding.targetId.isEmpty())
    {
        const QString virtualId = object.value(QStringLiteral("virtualId")).toString();
        const QString physicalId = object.value(QStringLiteral("physicalId")).toString();
        const int direction = object.value(QStringLiteral("direction")).toInt(0);
        if (direction == static_cast<int>(RobotSignalDirection::PhysicalToVirtual))
        {
            binding.sourceId = physicalId;
            binding.targetId = virtualId;
        }
        else
        {
            binding.sourceId = virtualId;
            binding.targetId = physicalId;
        }
    }
    return binding;
}

QJsonObject RobotSignalCanvasNodeLayout::toJson() const
{
    QJsonObject object;
    object.insert(QStringLiteral("objectId"), objectId);
    object.insert(QStringLiteral("kind"), kind);
    object.insert(QStringLiteral("x"), position.x());
    object.insert(QStringLiteral("y"), position.y());
    return object;
}

RobotSignalCanvasNodeLayout RobotSignalCanvasNodeLayout::fromJson(const QJsonObject& object)
{
    RobotSignalCanvasNodeLayout layout;
    layout.objectId = object.value(QStringLiteral("objectId")).toString();
    layout.kind = object.value(QStringLiteral("kind")).toString();
    layout.position = QPointF(
        object.value(QStringLiteral("x")).toDouble(),
        object.value(QStringLiteral("y")).toDouble());
    return layout;
}

QJsonObject RobotSignalGraph::toJson() const
{
    QJsonObject object;
    object.insert(QStringLiteral("runMode"), static_cast<int>(runMode));
    object.insert(QStringLiteral("sessions"), vectorToJsonArray(sessions, &RobotCommSession::toJson));
    object.insert(QStringLiteral("endpoints"), vectorToJsonArray(endpoints, &RobotPhysicalEndpoint::toJson));
    object.insert(QStringLiteral("virtualSignals"), vectorToJsonArray(virtualSignals, &RobotVirtualSignal::toJson));
    object.insert(QStringLiteral("bindings"), vectorToJsonArray(bindings, &RobotSignalBinding::toJson));
    object.insert(
        QStringLiteral("canvasLayout"),
        vectorToJsonArray(canvasLayout, &RobotSignalCanvasNodeLayout::toJson));
    return object;
}

RobotSignalGraph RobotSignalGraph::fromJson(const QJsonObject& object)
{
    RobotSignalGraph graph;
    graph.runMode = static_cast<RobotCommRunMode>(object.value(QStringLiteral("runMode")).toInt(0));
    graph.sessions = vectorFromJsonArray(object.value(QStringLiteral("sessions")).toArray(), RobotCommSession::fromJson);
    graph.endpoints = vectorFromJsonArray(object.value(QStringLiteral("endpoints")).toArray(), RobotPhysicalEndpoint::fromJson);
    graph.virtualSignals = vectorFromJsonArray(object.value(QStringLiteral("virtualSignals")).toArray(), RobotVirtualSignal::fromJson);
    graph.bindings = vectorFromJsonArray(object.value(QStringLiteral("bindings")).toArray(), RobotSignalBinding::fromJson);
    graph.canvasLayout = vectorFromJsonArray(
        object.value(QStringLiteral("canvasLayout")).toArray(),
        RobotSignalCanvasNodeLayout::fromJson);
    return graph;
}

const RobotCommSession* RobotSignalGraph::findSession(const QString& id) const
{
    for (const RobotCommSession& session : sessions)
    {
        if (session.id == id)
        {
            return &session;
        }
    }
    return nullptr;
}

const RobotPhysicalEndpoint* RobotSignalGraph::findEndpoint(const QString& id) const
{
    for (const RobotPhysicalEndpoint& endpoint : endpoints)
    {
        if (endpoint.id == id)
        {
            return &endpoint;
        }
    }
    return nullptr;
}

const RobotVirtualSignal* RobotSignalGraph::findVirtualSignal(const QString& id) const
{
    for (const RobotVirtualSignal& signal : virtualSignals)
    {
        if (signal.id == id)
        {
            return &signal;
        }
    }
    return nullptr;
}

const RobotVirtualSignal* RobotSignalGraph::findVirtualByName(const QString& name) const
{
    for (const RobotVirtualSignal& signal : virtualSignals)
    {
        if (signal.name == name)
        {
            return &signal;
        }
    }
    return nullptr;
}

const RobotVirtualSignal* RobotSignalGraph::findVirtualByArmAndName(const QString& armId, const QString& name) const
{
    for (const RobotVirtualSignal& signal : virtualSignals)
    {
        if (signal.armId == armId && signal.name == name)
        {
            return &signal;
        }
    }
    return nullptr;
}

const RobotSignalBinding* RobotSignalGraph::findBindingForVirtual(const QString& virtualId) const
{
    for (const RobotSignalBinding& binding : bindings)
    {
        if (binding.sourceId == virtualId || binding.targetId == virtualId)
        {
            return &binding;
        }
    }
    return nullptr;
}

const RobotSignalBinding* RobotSignalGraph::findBindingTo(const QString& targetId) const
{
    for (const RobotSignalBinding& binding : bindings)
    {
        if (binding.targetId == targetId)
        {
            return &binding;
        }
    }
    return nullptr;
}

const RobotSignalBinding* RobotSignalGraph::findBinding(const QString& bindingId) const
{
    for (const RobotSignalBinding& binding : bindings)
    {
        if (binding.id == bindingId)
        {
            return &binding;
        }
    }
    return nullptr;
}

QString RobotSignalGraph::objectDisplayName(const QString& objectId) const
{
    if (const RobotVirtualSignal* signal = findVirtualSignal(objectId))
    {
        return signal->name;
    }
    if (const RobotPhysicalEndpoint* endpoint = findEndpoint(objectId))
    {
        return endpoint->name;
    }
    return objectId;
}

QString robotCommDataTypeToString(RobotCommDataType type)
{
    switch (type)
    {
    case RobotCommDataType::Bool:
        return QStringLiteral("bool");
    case RobotCommDataType::Int:
    default:
        return QStringLiteral("int");
    }
}

RobotCommDataType robotCommDataTypeFromString(const QString& text)
{
    const QString normalized = text.trimmed().toLower();
    if (normalized == QStringLiteral("bool"))
    {
        return RobotCommDataType::Bool;
    }
    return RobotCommDataType::Int;
}

QString robotCommModbusAreaToString(RobotCommModbusArea area)
{
    switch (area)
    {
    case RobotCommModbusArea::Coil:
        return QStringLiteral("coil");
    case RobotCommModbusArea::DiscreteInput:
        return QStringLiteral("discreteInput");
    case RobotCommModbusArea::HoldingRegister:
        return QStringLiteral("holdingRegister");
    case RobotCommModbusArea::InputRegister:
        return QStringLiteral("inputRegister");
    case RobotCommModbusArea::Auto:
    default:
        return QStringLiteral("auto");
    }
}

RobotCommModbusArea robotCommModbusAreaFromString(const QString& text)
{
    const QString normalized = text.trimmed().toLower();
    if (normalized == QStringLiteral("coil"))
    {
        return RobotCommModbusArea::Coil;
    }
    if (normalized == QStringLiteral("discreteinput") || normalized == QStringLiteral("discrete"))
    {
        return RobotCommModbusArea::DiscreteInput;
    }
    if (normalized == QStringLiteral("holdingregister") || normalized == QStringLiteral("holding"))
    {
        return RobotCommModbusArea::HoldingRegister;
    }
    if (normalized == QStringLiteral("inputregister") || normalized == QStringLiteral("input"))
    {
        return RobotCommModbusArea::InputRegister;
    }
    return RobotCommModbusArea::Auto;
}

QString robotCommRoleToString(RobotCommRole role)
{
    return role == RobotCommRole::Server ? QStringLiteral("Server") : QStringLiteral("Client");
}

RobotCommRole robotCommRoleFromString(const QString& text)
{
    return text.compare(QStringLiteral("Server"), Qt::CaseInsensitive) == 0 ? RobotCommRole::Server
                                                                            : RobotCommRole::Client;
}

QString robotVirtualSignalOriginToString(RobotVirtualSignalOrigin origin)
{
    return origin == RobotVirtualSignalOrigin::Manual ? QStringLiteral("Manual") : QStringLiteral("Program");
}

RobotVirtualSignalOrigin robotVirtualSignalOriginFromString(const QString& text)
{
    return text.compare(QStringLiteral("Manual"), Qt::CaseInsensitive) == 0
               ? RobotVirtualSignalOrigin::Manual
               : RobotVirtualSignalOrigin::Program;
}

QString robotVirtualSignalSyncModeToString(RobotVirtualSignalSyncMode mode)
{
    return mode == RobotVirtualSignalSyncMode::Auto ? QStringLiteral("Auto") : QStringLiteral("Manual");
}

RobotVirtualSignalSyncMode robotVirtualSignalSyncModeFromString(const QString& text)
{
    return text.compare(QStringLiteral("Auto"), Qt::CaseInsensitive) == 0
               ? RobotVirtualSignalSyncMode::Auto
               : RobotVirtualSignalSyncMode::Manual;
}

int RobotPhysicalEndpoint::quantity() const
{
    return robotCommRangeCount(address, addressEnd);
}

bool RobotPhysicalEndpoint::isBatch() const
{
    return quantity() > 1;
}

int RobotVirtualSignal::quantity() const
{
    return robotCommRangeCount(address, addressEnd);
}

bool RobotVirtualSignal::isBatch() const
{
    return quantity() > 1;
}

int robotCommParseOffset(const QString& address)
{
    const QString trimmed = address.trimmed();
    if (trimmed.isEmpty())
    {
        return 0;
    }
    const int semi = trimmed.lastIndexOf(QLatin1Char(';'));
    const QString part = semi >= 0 ? trimmed.mid(semi + 1) : trimmed;
    bool ok = false;
    const int offset = part.toInt(&ok);
    return ok ? offset : 0;
}

int robotCommRangeCount(const QString& startAddress, const QString& endAddress)
{
    if (endAddress.trimmed().isEmpty())
    {
        return 1;
    }
    int start = robotCommParseOffset(startAddress);
    int end = robotCommParseOffset(endAddress);
    if (end < start)
    {
        const int tmp = start;
        start = end;
        end = tmp;
    }
    int count = end - start + 1;
    if (count < 1)
    {
        return 1;
    }
    if (count > 125)
    {
        return 125;
    }
    return count;
}

QString robotCommFormatValue(const QVariant& value)
{
    if (!value.isValid())
    {
        return QStringLiteral("[-]");
    }
    if (value.type() == QVariant::List)
    {
        QStringList parts;
        const QVariantList items = value.toList();
        parts.reserve(items.size());
        for (const QVariant& item : items)
        {
            if (item.type() == QVariant::Bool)
            {
                parts.append(item.toBool() ? QStringLiteral("1") : QStringLiteral("0"));
            }
            else
            {
                parts.append(QString::number(item.toInt()));
            }
        }
        return QStringLiteral("[%1]").arg(parts.join(QStringLiteral(", ")));
    }
    if (value.type() == QVariant::Bool)
    {
        return value.toBool() ? QStringLiteral("[1]") : QStringLiteral("[0]");
    }
    return QStringLiteral("[%1]").arg(value.toInt());
}

QVariant robotCommFillValue(RobotCommDataType type, int quantity, const QVariant& scalar)
{
    QVariant unit;
    if (scalar.type() == QVariant::List)
    {
        const QVariantList items = scalar.toList();
        unit = items.isEmpty() ? QVariant(0) : items.first();
    }
    else
    {
        unit = scalar;
    }
    if (type == RobotCommDataType::Bool)
    {
        unit = unit.type() == QVariant::Bool ? unit : QVariant(unit.toInt() != 0);
    }
    else
    {
        unit = QVariant(unit.toInt());
    }
    if (quantity <= 1)
    {
        return unit;
    }
    QVariantList list;
    list.reserve(quantity);
    for (int index = 0; index < quantity; ++index)
    {
        list.append(unit);
    }
    return list;
}

QVariant robotCommParseJsonValue(const QJsonValue& json)
{
    if (json.isArray())
    {
        QVariantList list;
        const QJsonArray array = json.toArray();
        list.reserve(array.size());
        for (const QJsonValue& item : array)
        {
            if (item.isBool())
            {
                list.append(item.toBool());
            }
            else
            {
                list.append(item.toInt());
            }
        }
        return list;
    }
    if (json.isBool())
    {
        return json.toBool();
    }
    if (json.isDouble() || json.isString())
    {
        return json.toInt();
    }
    return json.toVariant();
}
