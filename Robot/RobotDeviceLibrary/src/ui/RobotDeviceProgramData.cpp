#include "ui/RobotDeviceProgramData.h"

#include "data/RobotDataManager.h"
#include "data/RobotDataObject.h"
#include "simulation/RobotMotionInstructionType.h"

#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSet>
#include <QVariantMap>

namespace
{
    constexpr const char* kMetaInstructions = "instructions";
    constexpr const char* kMetaInstructionCount = "指令数";
    constexpr const char* kMetaInstructionType = "指令类型";
    constexpr const char* kMetaInstructionIndex = "指令序号";
    constexpr const char* kMetaPointRole = "点位角色";
    constexpr const char* kMetaDurationMs = "时长ms";
    constexpr const char* kMetaPoseX = "X_m";
    constexpr const char* kMetaPoseY = "Y_m";
    constexpr const char* kMetaPoseZ = "Z_m";
    constexpr const char* kMetaPoseRx = "Rx_deg";
    constexpr const char* kMetaPoseRy = "Ry_deg";
    constexpr const char* kMetaPoseRz = "Rz_deg";
    constexpr const char* kMetaSceneObjectId = "sceneObjectId";
    constexpr const char* kMetaArmDeviceId = "armDeviceId";

    QJsonObject poseToJson(const Pose6d& pose)
    {
        QJsonObject object;
        object.insert(QStringLiteral("x"), pose.x);
        object.insert(QStringLiteral("y"), pose.y);
        object.insert(QStringLiteral("z"), pose.z);
        object.insert(QStringLiteral("rx"), pose.rx);
        object.insert(QStringLiteral("ry"), pose.ry);
        object.insert(QStringLiteral("rz"), pose.rz);
        return object;
    }

    Pose6d poseFromJson(const QJsonObject& object)
    {
        Pose6d pose;
        pose.x = object.value(QStringLiteral("x")).toDouble();
        pose.y = object.value(QStringLiteral("y")).toDouble();
        pose.z = object.value(QStringLiteral("z")).toDouble();
        pose.rx = object.value(QStringLiteral("rx")).toDouble();
        pose.ry = object.value(QStringLiteral("ry")).toDouble();
        pose.rz = object.value(QStringLiteral("rz")).toDouble();
        return pose;
    }

    QString serializeProgram(const RobotRobotProgram& program)
    {
        return QString::fromUtf8(
            QJsonDocument(RobotDeviceProgramData::programToJson(program)).toJson(QJsonDocument::Compact));
    }

    bool deserializeProgram(const QString& jsonText, RobotRobotProgram& outProgram, QString* errorMessage)
    {
        outProgram.clear();
        if (jsonText.trimmed().isEmpty())
        {
            return true;
        }

        QJsonParseError parseError;
        const QJsonDocument document = QJsonDocument::fromJson(jsonText.toUtf8(), &parseError);
        if (parseError.error != QJsonParseError::NoError || !document.isArray())
        {
            if (errorMessage)
            {
                *errorMessage = QStringLiteral("程序 JSON 解析失败: %1").arg(parseError.errorString());
            }
            return false;
        }

        return RobotDeviceProgramData::programFromJson(document.array(), outProgram, errorMessage);
    }

    void upsertTrajectoryPoint(
        RobotDataManager* manager,
        const QString& programId,
        const QString& deviceId,
        const QString& pointId,
        const QString& displayName,
        const RobotMotionInstruction& instruction,
        int instructionIndex,
        const QString& role,
        const Pose6d& pose,
        int order,
        QSet<QString>& activeIds)
    {
        if (!manager || pointId.isEmpty())
        {
            return;
        }

        RobotDataObject object;
        object.id = pointId;
        object.name = displayName;
        object.side = RobotDataSide::Backend;
        object.kind = RobotDataKind::TrajectoryPoint;
        object.parentId = programId;
        object.metadata.insert(QString::fromLatin1(kMetaArmDeviceId), deviceId);
        object.metadata.insert(QString::fromLatin1(kMetaInstructionType),
            robotMotionInstructionTypeLabel(instruction.type));
        object.metadata.insert(QString::fromLatin1(kMetaInstructionIndex), instructionIndex + 1);
        object.metadata.insert(QString::fromLatin1(kMetaPointRole), role);
        object.metadata.insert(QString::fromLatin1(kMetaDurationMs), instruction.durationMs);
        object.metadata.insert(QString::fromLatin1(kMetaSceneObjectId), pointId);
        object.metadata.insert(QString::fromLatin1(kMetaPoseX), pose.x);
        object.metadata.insert(QString::fromLatin1(kMetaPoseY), pose.y);
        object.metadata.insert(QString::fromLatin1(kMetaPoseZ), pose.z);
        object.metadata.insert(QString::fromLatin1(kMetaPoseRx), pose.rx);
        object.metadata.insert(QString::fromLatin1(kMetaPoseRy), pose.ry);
        object.metadata.insert(QString::fromLatin1(kMetaPoseRz), pose.rz);
        object.metadata.insert(RobotDataMetadataKey::order(), order);
        manager->upsertObject(object);
        activeIds.insert(pointId);
    }
}

QJsonArray RobotDeviceProgramData::programToJson(const RobotRobotProgram& program)
{
    QJsonArray array;
    for (const RobotMotionInstruction& instruction : program.instructions())
    {
        QJsonObject object;
        object.insert(QStringLiteral("name"), instruction.name);
        object.insert(QStringLiteral("type"), static_cast<int>(instruction.type));
        object.insert(QStringLiteral("durationMs"), instruction.durationMs);
        object.insert(QStringLiteral("target"), poseToJson(instruction.target));
        object.insert(QStringLiteral("via"), poseToJson(instruction.via));
        object.insert(QStringLiteral("sceneObjectId"), instruction.sceneObjectId);
        object.insert(QStringLiteral("viaSceneObjectId"), instruction.viaSceneObjectId);
        object.insert(QStringLiteral("actionSignal"), instruction.actionSignal);
        object.insert(QStringLiteral("attachFrameId"), instruction.attachFrameId);
        object.insert(QStringLiteral("attachParentId"), instruction.attachParentId);
        array.append(object);
    }
    return array;
}

bool RobotDeviceProgramData::programFromJson(
    const QJsonArray& array,
    RobotRobotProgram& outProgram,
    QString* errorMessage)
{
    Q_UNUSED(errorMessage);
    outProgram.clear();
    for (const QJsonValue& value : array)
    {
        const QJsonObject object = value.toObject();
        RobotMotionInstruction instruction;
        instruction.name = object.value(QStringLiteral("name")).toString();
        // 旧版 Action=3 与现 Wait=3 数值一致，可直接映射。
        instruction.type = static_cast<RobotMotionInstructionType>(
            object.value(QStringLiteral("type")).toInt(static_cast<int>(RobotMotionInstructionType::P2P)));
        instruction.durationMs = object.value(QStringLiteral("durationMs")).toInt(2000);
        instruction.target = poseFromJson(object.value(QStringLiteral("target")).toObject());
        instruction.via = poseFromJson(object.value(QStringLiteral("via")).toObject());
        instruction.sceneObjectId = object.value(QStringLiteral("sceneObjectId")).toString();
        instruction.viaSceneObjectId = object.value(QStringLiteral("viaSceneObjectId")).toString();
        instruction.actionSignal = object.value(QStringLiteral("actionSignal")).toString();
        instruction.attachFrameId = object.value(QStringLiteral("attachFrameId")).toString();
        instruction.attachParentId = object.value(QStringLiteral("attachParentId")).toString();
        outProgram.addInstruction(instruction);
    }
    return true;
}

void RobotDeviceProgramData::syncProgramTree(
    RobotDataManager* manager,
    const QString& deviceId,
    const QString& armDisplayName,
    const RobotRobotProgram& program)
{
    if (!manager || deviceId.isEmpty())
    {
        return;
    }

    const QString armId = armObjectId(deviceId);
    if (!manager->objectById(armId).isValid())
    {
        return;
    }

    const QString programId = programObjectId(deviceId);
    RobotDataObject programObject;
    programObject.id = programId;
    programObject.name = QStringLiteral("程序");
    programObject.side = RobotDataSide::Backend;
    programObject.kind = RobotDataKind::RobotProgram;
    programObject.parentId = armId;
    programObject.metadata.insert(QString::fromLatin1(kMetaArmDeviceId), deviceId);
    programObject.metadata.insert(QString::fromLatin1(kMetaInstructionCount), program.instructionCount());
    programObject.metadata.insert(QString::fromLatin1(kMetaInstructions), serializeProgram(program));
    programObject.metadata.insert(RobotDataMetadataKey::order(), 0);
    if (!armDisplayName.isEmpty())
    {
        programObject.metadata.insert(QStringLiteral("所属机械臂"), armDisplayName);
    }
    manager->upsertObject(programObject);

    QSet<QString> activeIds;
    for (int index = 0; index < program.instructionCount(); ++index)
    {
        const RobotMotionInstruction& instruction = program.instructions()[index];
        const int baseOrder = (index + 1) * 10;

        if (robotInstructionIsLogic(instruction.type))
        {
            QString role = QStringLiteral("wait");
            QString defaultName = QStringLiteral("WAIT_%1").arg(index + 1);
            switch (instruction.type)
            {
            case RobotMotionInstructionType::Wait:
                role = QStringLiteral("wait");
                defaultName = QStringLiteral("WAIT_%1").arg(index + 1);
                break;
            case RobotMotionInstructionType::On:
                role = QStringLiteral("on");
                defaultName = QStringLiteral("ON_%1").arg(index + 1);
                break;
            case RobotMotionInstructionType::Off:
                role = QStringLiteral("off");
                defaultName = QStringLiteral("OFF_%1").arg(index + 1);
                break;
            case RobotMotionInstructionType::AttachFrame:
                role = QStringLiteral("attachFrame");
                defaultName = QStringLiteral("ATTACH_%1").arg(index + 1);
                break;
            default:
                break;
            }
            const QString pointId = instruction.sceneObjectId.isEmpty()
                ? QStringLiteral("__backend_logic_%1_%2__").arg(deviceId).arg(index)
                : instruction.sceneObjectId;
            upsertTrajectoryPoint(
                manager,
                programId,
                deviceId,
                pointId,
                instruction.name.isEmpty() ? defaultName : instruction.name,
                instruction,
                index,
                role,
                Pose6d{},
                baseOrder,
                activeIds);
            continue;
        }

        if (!instruction.sceneObjectId.isEmpty())
        {
            upsertTrajectoryPoint(
                manager,
                programId,
                deviceId,
                instruction.sceneObjectId,
                instruction.name.isEmpty()
                    ? QStringLiteral("%1_%2")
                        .arg(robotMotionInstructionTypeLabel(instruction.type))
                        .arg(index + 1)
                    : instruction.name,
                instruction,
                index,
                QStringLiteral("target"),
                instruction.target,
                baseOrder,
                activeIds);
        }

        if (instruction.type == RobotMotionInstructionType::Circular &&
            !instruction.viaSceneObjectId.isEmpty())
        {
            upsertTrajectoryPoint(
                manager,
                programId,
                deviceId,
                instruction.viaSceneObjectId,
                (instruction.name.isEmpty()
                    ? QStringLiteral("ARC_%1").arg(index + 1)
                    : instruction.name) + QStringLiteral("_via"),
                instruction,
                index,
                QStringLiteral("via"),
                instruction.via,
                baseOrder + 1,
                activeIds);
        }
    }

    const QList<RobotDataObject> children = manager->childObjects(programId);
    for (const RobotDataObject& child : children)
    {
        if (!activeIds.contains(child.id))
        {
            manager->removeObject(child.id);
        }
    }
}

bool RobotDeviceProgramData::loadProgramFromDataManager(
    RobotDataManager* manager,
    const QString& deviceId,
    RobotRobotProgram& outProgram,
    QString* errorMessage)
{
    outProgram.clear();
    if (!manager || deviceId.isEmpty())
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("数据管理器或设备 ID 无效");
        }
        return false;
    }

    const RobotDataObject programObject = manager->objectById(programObjectId(deviceId));
    if (!programObject.isValid())
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("数据管理器中未找到该机械臂下的程序节点");
        }
        return false;
    }

    const QString jsonText = programObject.metadata.value(QString::fromLatin1(kMetaInstructions)).toString();
    if (!deserializeProgram(jsonText, outProgram, errorMessage))
    {
        return false;
    }
    return true;
}
