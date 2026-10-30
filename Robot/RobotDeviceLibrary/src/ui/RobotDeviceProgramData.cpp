#include "ui/RobotDeviceProgramData.h"



#include "core/RobotTransform3d.h"

#include "data/RobotDataManager.h"

#include "data/RobotDataObject.h"

#include "simulation/RobotArmFrameKinematics.h"

#include "simulation/RobotArmFrameSet.h"

#include "simulation/RobotProgramNode.h"

#include "simulation/RobotMotionInstructionType.h"



#include <QJsonArray>

#include <QJsonDocument>

#include <QJsonObject>

#include <QSet>

#include <QUuid>

#include <QVariantMap>

#include <functional>



namespace

{

    constexpr int kLegacyAttachFrameType = 6;



    bool isModernFrameInstructionJson(const QJsonObject& object)

    {

        // SetUserFrame 与旧版 AttachFrame 同为 type=6；现代指令带 frameEntryId 字段。

        return object.contains(QStringLiteral("frameEntryId"));

    }



    constexpr const char* kMetaInstructions = "instructions";

    constexpr const char* kMetaProgramSet = "programSet";

    constexpr const char* kMetaActiveProgramId = "activeProgramId";

    constexpr const char* kMetaSceneObjectId = "sceneObjectId";

    constexpr const char* kMetaArmDeviceId = "armDeviceId";

    constexpr const char* kMetaProgramId = "programId";

    constexpr const char* kMetaProgramName = "programName";



    QString metaInstructionCountKey()

    {

        return QStringLiteral("指令数");

    }



    QString metaInstructionTypeKey()

    {

        return QStringLiteral("指令类型");

    }



    QString metaInstructionIndexKey()

    {

        return QStringLiteral("指令序号");

    }



    QString metaDurationMsKey()

    {

        return QStringLiteral("时长ms");

    }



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



    void migrateLegacyPoseAnglesToDegrees(Pose6d& pose)

    {

        pose.rx = MathUtils::radToDeg(pose.rx);

        pose.ry = MathUtils::radToDeg(pose.ry);

        pose.rz = MathUtils::radToDeg(pose.rz);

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



    QString pathKeyFromPath(const QVector<int>& path)

    {

        QStringList parts;

        for (int index : path)

        {

            parts << QString::number(index);

        }

        return parts.join(QLatin1Char('_'));

    }



    QString parentObjectIdForPath(

        const QString& deviceId,

        const QString& entryId,

        const QVector<int>& parentPath)

    {

        if (parentPath.isEmpty())

        {

            return RobotDeviceProgramData::programEntryObjectId(deviceId, entryId);

        }

        return RobotDeviceProgramData::programNodeObjectId(

            deviceId,

            entryId,

            pathKeyFromPath(parentPath));

    }



    void fillPoseMetadata(QVariantMap& metadata, const Pose6d& pose, const char* prefix)

    {

        metadata.insert(QString::fromLatin1(prefix) + QStringLiteral("_x_mm"), pose.x);

        metadata.insert(QString::fromLatin1(prefix) + QStringLiteral("_y_mm"), pose.y);

        metadata.insert(QString::fromLatin1(prefix) + QStringLiteral("_z_mm"), pose.z);

        metadata.insert(QString::fromLatin1(prefix) + QStringLiteral("_rx_deg"), pose.rx);

        metadata.insert(QString::fromLatin1(prefix) + QStringLiteral("_ry_deg"), pose.ry);

        metadata.insert(QString::fromLatin1(prefix) + QStringLiteral("_rz_deg"), pose.rz);

    }



    void fillInstructionMetadata(

        RobotDataObject& object,

        const RobotMotionInstruction& instruction,

        int flatIndex)

    {

        object.metadata.insert(

            metaInstructionTypeKey(),

            robotMotionInstructionTypeLabel(instruction.type));

        object.metadata.insert(metaInstructionIndexKey(), flatIndex);



        if (instruction.durationMs > 0)

        {

            object.metadata.insert(metaDurationMsKey(), instruction.durationMs);

        }

        if (!instruction.actionSignal.isEmpty())

        {

            object.metadata.insert(QStringLiteral("信号"), instruction.actionSignal);

        }

        if (!instruction.calledProgramId.isEmpty())

        {

            object.metadata.insert(QStringLiteral("调用程序"), instruction.calledProgramId);

        }

        if (!instruction.frameEntryId.isEmpty())

        {

            object.metadata.insert(QStringLiteral("坐标系"), instruction.frameEntryId);

        }

        if (!instruction.sceneObjectId.isEmpty())

        {

            object.metadata.insert(QString::fromLatin1(kMetaSceneObjectId), instruction.sceneObjectId);

        }

        if (!instruction.viaSceneObjectId.isEmpty())

        {

            object.metadata.insert(QStringLiteral("中间点场景对象"), instruction.viaSceneObjectId);

        }

        if (instruction.targetInUserFrame)

        {

            object.metadata.insert(QStringLiteral("目标坐标系"), QStringLiteral("UF/TCP"));

        }

        if (!instruction.userFrameEntryId.isEmpty())

        {

            object.metadata.insert(QStringLiteral("用户坐标系"), instruction.userFrameEntryId);

        }

        if (!instruction.toolFrameEntryId.isEmpty())

        {

            object.metadata.insert(QStringLiteral("工具坐标系"), instruction.toolFrameEntryId);

        }



        if (robotInstructionIsMotion(instruction.type))

        {

            fillPoseMetadata(object.metadata, instruction.target, "target");

            if (instruction.type == RobotMotionInstructionType::Circular)

            {

                fillPoseMetadata(object.metadata, instruction.via, "via");

            }

        }

    }



    void syncProgramEntryTree(

        RobotDataManager* manager,

        const QString& deviceId,

        const QString& entryId,

        const RobotRobotProgram& program,

        QSet<QString>& activeIds)

    {

        const QString entryParentId = RobotDeviceProgramData::programEntryObjectId(deviceId, entryId);

        int flatIndex = 0;



        const std::function<void(const QVector<RobotProgramNode>&, const QVector<int>&, int&)> syncNodes =

            [&](const QVector<RobotProgramNode>& nodes, const QVector<int>& parentPath, int& order) {

                for (int index = 0; index < nodes.size(); ++index)

                {

                    QVector<int> path = parentPath;

                    path.append(index);

                    const QString pathKey = pathKeyFromPath(path);

                    const QString nodeId = RobotDeviceProgramData::programNodeObjectId(deviceId, entryId, pathKey);

                    const RobotProgramNode& node = nodes[index];



                    RobotDataObject nodeObject;

                    nodeObject.id = nodeId;

                    nodeObject.parentId = parentObjectIdForPath(deviceId, entryId, parentPath);

                    nodeObject.side = RobotDataSide::Backend;

                    nodeObject.metadata.insert(RobotDataMetadataKey::order(), order++);



                    if (node.isGroup())

                    {

                        nodeObject.name = node.groupName.isEmpty() ? QStringLiteral("分组") : node.groupName;

                        nodeObject.kind = RobotDataKind::Branch;

                        manager->upsertObject(nodeObject);

                        activeIds.insert(nodeId);



                        int childOrder = 0;

                        syncNodes(node.children, path, childOrder);

                        continue;

                    }



                    const RobotMotionInstruction& instruction = node.instruction;

                    nodeObject.name = instruction.name.isEmpty()

                        ? robotMotionInstructionTypeLabel(instruction.type)

                        : instruction.name;

                    nodeObject.kind = RobotDataKind::RuntimeObject;

                    fillInstructionMetadata(nodeObject, instruction, flatIndex++);

                    manager->upsertObject(nodeObject);

                    activeIds.insert(nodeId);

                }

            };



        int rootOrder = 0;

        syncNodes(program.roots(), {}, rootOrder);



        QStringList staleNodeIds;

        const std::function<void(const QString&)> collectExistingNodes =

            [&](const QString& parentId) {

                for (const RobotDataObject& child : manager->childObjects(parentId))

                {

                    if (!child.id.startsWith(QStringLiteral("__backend_pnode_")))

                    {

                        continue;

                    }

                    staleNodeIds.append(child.id);

                    collectExistingNodes(child.id);

                }

            };

        collectExistingNodes(entryParentId);



        for (const QString& staleId : staleNodeIds)

        {

            if (!activeIds.contains(staleId))

            {

                manager->removeObject(staleId);

            }

        }

    }



    QString serializeArmProgramBundle(

        const RobotArmProgramSet& programSet,

        const RobotArmFrameSet& frameSet)

    {

        return QString::fromUtf8(

            QJsonDocument(RobotDeviceProgramData::armProgramBundleToJson(programSet, frameSet))

                .toJson(QJsonDocument::Compact));

    }



    bool deserializeArmProgramBundle(

        const QString& jsonText,

        RobotArmProgramSet& outProgramSet,

        RobotArmFrameSet& outFrameSet,

        QString* errorMessage)

    {

        outProgramSet = RobotArmProgramSet::createDefault();

        outFrameSet = RobotArmFrameSet::createDefault();

        if (jsonText.trimmed().isEmpty())

        {

            return true;

        }



        QJsonParseError parseError;

        const QJsonDocument document = QJsonDocument::fromJson(jsonText.toUtf8(), &parseError);

        if (parseError.error != QJsonParseError::NoError || !document.isObject())

        {

            if (errorMessage)

            {

                *errorMessage = QStringLiteral("程序集 JSON 解析失败: %1").arg(parseError.errorString());

            }

            return false;

        }



        return RobotDeviceProgramData::armProgramBundleFromJson(

            document.object(),

            outProgramSet,

            outFrameSet,

            errorMessage);

    }



    QString frameKindToString(RobotArmFrameKind kind)

    {

        return kind == RobotArmFrameKind::Tool ? QStringLiteral("Tool") : QStringLiteral("User");

    }



    RobotArmFrameKind frameKindFromString(const QString& text)

    {

        return text == QStringLiteral("Tool") ? RobotArmFrameKind::Tool : RobotArmFrameKind::User;

    }



    RobotMotionInstruction migrateLegacyAttachFrame(

        const QJsonObject& object,

        RobotArmFrameSet* frameSet)

    {

        RobotMotionInstruction instruction;

        instruction.name = object.value(QStringLiteral("name")).toString();

        if (instruction.name.isEmpty())

        {

            instruction.name = QStringLiteral("SetUF");

        }

        instruction.type = RobotMotionInstructionType::SetUserFrame;

        instruction.durationMs = object.value(QStringLiteral("durationMs")).toInt(200);



        if (frameSet)

        {

            RobotArmFrameEntry entry;

            entry.name = instruction.name;

            entry.kind = RobotArmFrameKind::User;

            entry.controllerIndex = frameSet->nextControllerIndex(RobotArmFrameKind::User);

            entry.poseInWorld = poseFromJson(object.value(QStringLiteral("target")).toObject());

            if (frameSet->addEntry(entry))

            {

                instruction.frameEntryId = entry.id;

            }

            else

            {

                instruction.frameEntryId = frameSet->activeUserFrameId();

            }

        }

        return instruction;

    }



    bool deserializeLegacyProgram(

        const QString& jsonText,

        RobotArmProgramSet& outProgramSet,

        QString* errorMessage)

    {

        outProgramSet = RobotArmProgramSet::createDefault();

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



        RobotRobotProgram legacyProgram;

        if (!RobotDeviceProgramData::programFromJson(document.array(), legacyProgram, errorMessage))

        {

            return false;

        }



        if (RobotArmProgramEntry* mainEntry = outProgramSet.findEntry(RobotArmProgramSet::mainProgramId()))

        {

            mainEntry->program = legacyProgram;

        }

        outProgramSet.setActiveProgramId(RobotArmProgramSet::mainProgramId());

        return true;

    }



    QJsonObject instructionToJsonObject(const RobotMotionInstruction& instruction)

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

        object.insert(QStringLiteral("waitMode"), static_cast<int>(instruction.waitMode));

        object.insert(QStringLiteral("actionValue"), instruction.actionValue);

        object.insert(QStringLiteral("calledProgramId"), instruction.calledProgramId);

        object.insert(QStringLiteral("frameEntryId"), instruction.frameEntryId);

        if (robotInstructionIsMotion(instruction.type) && instruction.targetInUserFrame)

        {

            object.insert(QStringLiteral("targetSpace"), QStringLiteral("user_tcp"));

        }

        if (!instruction.userFrameEntryId.isEmpty())

        {

            object.insert(QStringLiteral("userFrameEntryId"), instruction.userFrameEntryId);

        }

        if (!instruction.toolFrameEntryId.isEmpty())

        {

            object.insert(QStringLiteral("toolFrameEntryId"), instruction.toolFrameEntryId);

        }

        return object;

    }



    RobotMotionInstruction instructionFromJsonObject(const QJsonObject& object)

    {

        const int typeInt = object.value(QStringLiteral("type")).toInt(static_cast<int>(RobotMotionInstructionType::P2P));

        RobotMotionInstruction instruction;

        instruction.name = object.value(QStringLiteral("name")).toString();

        instruction.type = static_cast<RobotMotionInstructionType>(typeInt);

        instruction.durationMs = object.value(QStringLiteral("durationMs")).toInt(2000);

        instruction.target = poseFromJson(object.value(QStringLiteral("target")).toObject());

        instruction.via = poseFromJson(object.value(QStringLiteral("via")).toObject());

        instruction.sceneObjectId = object.value(QStringLiteral("sceneObjectId")).toString();

        instruction.viaSceneObjectId = object.value(QStringLiteral("viaSceneObjectId")).toString();

        instruction.actionSignal = object.value(QStringLiteral("actionSignal")).toString();

        instruction.waitMode = static_cast<RobotWaitMode>(object.value(QStringLiteral("waitMode")).toInt(0));

        instruction.actionValue = object.value(QStringLiteral("actionValue")).toInt(0);

        instruction.calledProgramId = object.value(QStringLiteral("calledProgramId")).toString();

        instruction.frameEntryId = object.value(QStringLiteral("frameEntryId")).toString();

        instruction.targetInUserFrame =

            object.value(QStringLiteral("targetSpace")).toString() == QStringLiteral("user_tcp");

        instruction.userFrameEntryId = object.value(QStringLiteral("userFrameEntryId")).toString();

        instruction.toolFrameEntryId = object.value(QStringLiteral("toolFrameEntryId")).toString();

        if (!instruction.targetInUserFrame &&

            (!instruction.userFrameEntryId.isEmpty() || !instruction.toolFrameEntryId.isEmpty()))

        {

            instruction.targetInUserFrame = true;

        }

        return instruction;

    }



    void migrateInstructionNodeTargets(

        RobotProgramNode& node,

        const RobotArmFrameEntry& userFrame,

        const RobotArmFrameEntry& toolFrame,

        const Pose6d& flangeInBase)

    {

        if (node.isGroup())

        {

            for (RobotProgramNode& child : node.children)

            {

                migrateInstructionNodeTargets(child, userFrame, toolFrame, flangeInBase);

            }

            return;

        }



        RobotMotionInstruction& instruction = node.instruction;

        if (!robotInstructionIsMotion(instruction.type) || instruction.targetInUserFrame)

        {

            return;

        }



        instruction.target = RobotArmFrameKinematics::flangeInBaseToTcpInUserFrame(

            instruction.target,

            userFrame,

            toolFrame);

        if (instruction.type == RobotMotionInstructionType::Circular)

        {

            instruction.via = RobotArmFrameKinematics::flangeInBaseToTcpInUserFrame(

                instruction.via,

                userFrame,

                toolFrame);

        }

        instruction.targetInUserFrame = true;

        instruction.userFrameEntryId = userFrame.id;

        instruction.toolFrameEntryId = toolFrame.id;

    }



    QJsonObject nodeToJson(const RobotProgramNode& node)

    {

        if (node.isGroup())

        {

            QJsonObject object;

            object.insert(QStringLiteral("kind"), QStringLiteral("group"));

            object.insert(QStringLiteral("name"), node.groupName);

            QJsonArray children;

            for (const RobotProgramNode& child : node.children)

            {

                children.append(nodeToJson(child));

            }

            object.insert(QStringLiteral("children"), children);

            return object;

        }



        QJsonObject object = instructionToJsonObject(node.instruction);

        object.insert(QStringLiteral("kind"), QStringLiteral("instruction"));

        return object;

    }



    bool nodeFromJson(

        const QJsonValue& value,

        RobotProgramNode& outNode,

        RobotArmFrameSet* frameSet,

        QString* errorMessage)

    {

        const QJsonObject object = value.toObject();

        const QString kind = object.value(QStringLiteral("kind")).toString();

        if (kind == QStringLiteral("group"))

        {

            outNode = RobotProgramNode::makeGroup(object.value(QStringLiteral("name")).toString());

            const QJsonArray children = object.value(QStringLiteral("children")).toArray();

            for (const QJsonValue& childValue : children)

            {

                RobotProgramNode childNode;

                if (!nodeFromJson(childValue, childNode, frameSet, errorMessage))

                {

                    return false;

                }

                outNode.children.append(childNode);

            }

            return true;

        }



        const int typeInt = object.value(QStringLiteral("type")).toInt(static_cast<int>(RobotMotionInstructionType::P2P));

        if (typeInt == kLegacyAttachFrameType)

        {

            outNode = RobotProgramNode::makeInstruction(

                isModernFrameInstructionJson(object)

                    ? instructionFromJsonObject(object)

                    : migrateLegacyAttachFrame(object, frameSet));

            return true;

        }

        if (typeInt == static_cast<int>(RobotMotionInstructionType::Group))

        {

            outNode = RobotProgramNode::makeGroup(object.value(QStringLiteral("name")).toString());

            return true;

        }



        outNode = RobotProgramNode::makeInstruction(instructionFromJsonObject(object));

        return true;

    }



    bool programFromJsonInternal(

        const QJsonArray& array,

        RobotRobotProgram& outProgram,

        RobotArmFrameSet* frameSet,

        QString* errorMessage)

    {

        outProgram.clear();

        for (const QJsonValue& value : array)

        {

            const QJsonObject object = value.toObject();

            if (object.contains(QStringLiteral("kind")))

            {

                RobotProgramNode node;

                if (!nodeFromJson(value, node, frameSet, errorMessage))

                {

                    continue;

                }

                outProgram.addRootNode(node);

                continue;

            }



            const int typeInt =

                object.value(QStringLiteral("type")).toInt(static_cast<int>(RobotMotionInstructionType::P2P));

            if (typeInt == kLegacyAttachFrameType)

            {

                outProgram.addRootNode(RobotProgramNode::makeInstruction(

                    isModernFrameInstructionJson(object)

                        ? instructionFromJsonObject(object)

                        : migrateLegacyAttachFrame(object, frameSet)));

                continue;

            }

            outProgram.addRootNode(RobotProgramNode::makeInstruction(instructionFromJsonObject(object)));

        }

        return true;

    }



    bool programSetFromJsonInternal(

        const QJsonObject& object,

        RobotArmProgramSet& outProgramSet,

        RobotArmFrameSet* frameSet,

        QString* errorMessage)

    {

        outProgramSet = RobotArmProgramSet::createDefault();

        const QJsonArray programsArray = object.value(QStringLiteral("programs")).toArray();

        if (programsArray.isEmpty())

        {

            return true;

        }



        outProgramSet.programs().clear();

        for (const QJsonValue& value : programsArray)

        {

            const QJsonObject entryObject = value.toObject();

            RobotArmProgramEntry entry;

            entry.id = entryObject.value(QStringLiteral("id")).toString();

            entry.name = entryObject.value(QStringLiteral("name")).toString();

            entry.isMain = entryObject.value(QStringLiteral("isMain")).toBool(false);

            if (entry.id.isEmpty())

            {

                continue;

            }

            if (entry.isMain)

            {

                entry.id = RobotArmProgramSet::mainProgramId();

                if (entry.name.isEmpty())

                {

                    entry.name = QStringLiteral("主程序");

                }

            }

            if (!programFromJsonInternal(

                    entryObject.value(QStringLiteral("instructions")).toArray(),

                    entry.program,

                    frameSet,

                    errorMessage))

            {

                return false;

            }

            outProgramSet.programs().append(entry);

        }



        outProgramSet.setActiveProgramId(object.value(QString::fromLatin1(kMetaActiveProgramId)).toString());

        if (!outProgramSet.findEntry(outProgramSet.activeProgramId()))

        {

            outProgramSet.setActiveProgramId(RobotArmProgramSet::mainProgramId());

        }

        return true;

    }

} // namespace



QJsonObject RobotDeviceProgramData::instructionToJson(const RobotMotionInstruction& instruction)

{

    return instructionToJsonObject(instruction);

}



RobotMotionInstruction RobotDeviceProgramData::instructionFromJson(const QJsonObject& object)

{

    return instructionFromJsonObject(object);

}



QJsonArray RobotDeviceProgramData::programToJson(const RobotRobotProgram& program)

{

    QJsonArray array;

    for (const RobotProgramNode& node : program.roots())

    {

        array.append(nodeToJson(node));

    }

    return array;

}



bool RobotDeviceProgramData::programFromJson(

    const QJsonArray& array,

    RobotRobotProgram& outProgram,

    QString* errorMessage)

{

    return programFromJsonInternal(array, outProgram, nullptr, errorMessage);

}



QJsonObject RobotDeviceProgramData::frameSetToJson(const RobotArmFrameSet& frameSet)

{

    QJsonObject root;

    root.insert(QStringLiteral("schemaVersion"), 3);

    root.insert(QStringLiteral("poseAngleUnit"), QStringLiteral("deg"));

    root.insert(QStringLiteral("activeUserFrameId"), frameSet.activeUserFrameId());

    root.insert(QStringLiteral("activeToolFrameId"), frameSet.activeToolFrameId());



    QJsonArray entriesArray;

    for (const RobotArmFrameEntry& entry : frameSet.entries())

    {

        QJsonObject entryObject;

        entryObject.insert(QStringLiteral("id"), entry.id);

        entryObject.insert(QStringLiteral("name"), entry.name);

        entryObject.insert(QStringLiteral("kind"), frameKindToString(entry.kind));

        entryObject.insert(QStringLiteral("controllerIndex"), entry.controllerIndex);

        entryObject.insert(QStringLiteral("sceneObjectId"), entry.sceneObjectId);

        entryObject.insert(QStringLiteral("visibleInViewport"), entry.visibleInViewport);

        if (entry.kind == RobotArmFrameKind::Tool)

        {

            entryObject.insert(QStringLiteral("poseSpace"), QStringLiteral("flange"));

            entryObject.insert(QStringLiteral("poseFlange"), poseToJson(entry.poseInFlange));

        }

        else

        {

            entryObject.insert(QStringLiteral("poseSpace"), QStringLiteral("world"));

            entryObject.insert(QStringLiteral("pose"), poseToJson(entry.poseInWorld));

        }

        entriesArray.append(entryObject);

    }

    root.insert(QStringLiteral("entries"), entriesArray);

    return root;

}



bool RobotDeviceProgramData::frameSetFromJson(

    const QJsonObject& object,

    RobotArmFrameSet& outFrameSet,

    QString* errorMessage)

{

    outFrameSet = RobotArmFrameSet::createDefault();

    const int schemaVersion = object.value(QStringLiteral("schemaVersion")).toInt(1);

    const bool anglesInDegrees =

        object.value(QStringLiteral("poseAngleUnit")).toString() == QStringLiteral("deg") ||

        schemaVersion >= 3;

    const QJsonArray entriesArray = object.value(QStringLiteral("entries")).toArray();

    if (entriesArray.isEmpty())

    {

        return true;

    }



    outFrameSet.entries().clear();

    for (const QJsonValue& value : entriesArray)

    {

        const QJsonObject entryObject = value.toObject();

        RobotArmFrameEntry entry;

        entry.id = entryObject.value(QStringLiteral("id")).toString();

        entry.name = entryObject.value(QStringLiteral("name")).toString();

        entry.kind = frameKindFromString(entryObject.value(QStringLiteral("kind")).toString());

        entry.controllerIndex = entryObject.value(QStringLiteral("controllerIndex")).toInt(0);

        entry.sceneObjectId = entryObject.value(QStringLiteral("sceneObjectId")).toString();

        if (entryObject.contains(QStringLiteral("visibleInViewport")))

        {

            entry.visibleInViewport = entryObject.value(QStringLiteral("visibleInViewport")).toBool(true);

        }

        const QString poseSpace = entryObject.value(QStringLiteral("poseSpace")).toString();

        if (entry.kind == RobotArmFrameKind::Tool)

        {

            if (poseSpace == QStringLiteral("flange"))

            {

                const QJsonObject flangePoseObject = entryObject.contains(QStringLiteral("poseFlange"))

                    ? entryObject.value(QStringLiteral("poseFlange")).toObject()

                    : entryObject.value(QStringLiteral("pose")).toObject();

                entry.poseInFlange = poseFromJson(flangePoseObject);

            }

            else

            {

                entry.poseInWorld = poseFromJson(entryObject.value(QStringLiteral("pose")).toObject());

            }

        }

        else

        {

            entry.poseInWorld = poseFromJson(entryObject.value(QStringLiteral("pose")).toObject());

        }

        if (!anglesInDegrees)

        {

            if (entry.kind == RobotArmFrameKind::Tool)

            {

                migrateLegacyPoseAnglesToDegrees(entry.poseInFlange);

            }

            else

            {

                migrateLegacyPoseAnglesToDegrees(entry.poseInWorld);

            }

        }

        if (entry.id.isEmpty())

        {

            continue;

        }

        outFrameSet.entries().push_back(entry);

    }



    if (outFrameSet.entries().isEmpty())

    {

        outFrameSet = RobotArmFrameSet::createDefault();

    }



    outFrameSet.setActiveUserFrameId(object.value(QStringLiteral("activeUserFrameId")).toString());

    outFrameSet.setActiveToolFrameId(object.value(QStringLiteral("activeToolFrameId")).toString());

    return true;

}



QJsonObject RobotDeviceProgramData::armProgramBundleToJson(

    const RobotArmProgramSet& programSet,

    const RobotArmFrameSet& frameSet)

{

    QJsonObject root = programSetToJson(programSet);

    root.insert(QStringLiteral("frameSet"), frameSetToJson(frameSet));

    return root;

}



bool RobotDeviceProgramData::armProgramBundleFromJson(

    const QJsonObject& object,

    RobotArmProgramSet& outProgramSet,

    RobotArmFrameSet& outFrameSet,

    QString* errorMessage)

{

    outProgramSet = RobotArmProgramSet::createDefault();

    outFrameSet = RobotArmFrameSet::createDefault();

    if (object.contains(QStringLiteral("frameSet")))

    {

        if (!frameSetFromJson(object.value(QStringLiteral("frameSet")).toObject(), outFrameSet, errorMessage))

        {

            return false;

        }

    }

    return programSetFromJsonInternal(object, outProgramSet, &outFrameSet, errorMessage);

}



QJsonObject RobotDeviceProgramData::programSetToJson(const RobotArmProgramSet& programSet)

{

    QJsonObject root;

    root.insert(QString::fromLatin1(kMetaActiveProgramId), programSet.activeProgramId());



    QJsonArray programsArray;

    for (const RobotArmProgramEntry& entry : programSet.programs())

    {

        QJsonObject entryObject;

        entryObject.insert(QStringLiteral("id"), entry.id);

        entryObject.insert(QStringLiteral("name"), entry.name);

        entryObject.insert(QStringLiteral("isMain"), entry.isMain);

        entryObject.insert(QStringLiteral("instructions"), programToJson(entry.program));

        programsArray.append(entryObject);

    }

    root.insert(QStringLiteral("programs"), programsArray);

    return root;

}



bool RobotDeviceProgramData::programSetFromJson(

    const QJsonObject& object,

    RobotArmProgramSet& outProgramSet,

    QString* errorMessage)

{

    RobotArmFrameSet unusedFrameSet = RobotArmFrameSet::createDefault();

    return programSetFromJsonInternal(object, outProgramSet, &unusedFrameSet, errorMessage);

}



namespace

{

struct DataManagerBatchGuard

{

    explicit DataManagerBatchGuard(RobotDataManager* manager)

        : manager_(manager)

    {

        if (manager_)

        {

            manager_->beginBatchUpdate();

        }

    }



    ~DataManagerBatchGuard()

    {

        if (manager_)

        {

            manager_->endBatchUpdate();

        }

    }



    RobotDataManager* manager_ = nullptr;

};

} // namespace



void RobotDeviceProgramData::syncArmProgramData(

    RobotDataManager* manager,

    const QString& deviceId,

    const QString& armDisplayName,

    const RobotArmProgramSet& programSet,

    const RobotArmFrameSet& frameSet)

{

    const DataManagerBatchGuard batch(manager);

    syncProgramSet(manager, deviceId, armDisplayName, programSet, &frameSet);

    if (!manager || deviceId.isEmpty())

    {

        return;

    }



    const RobotDataObject programObject = manager->objectById(programObjectId(deviceId));

    if (!programObject.isValid())

    {

        return;

    }



    QSet<QString> activeFrameIds;

    int frameOrder = 0;

    for (const RobotArmFrameEntry& entry : frameSet.entries())

    {

        RobotDataObject frameObject;

        frameObject.id = frameObjectId(deviceId, entry.id);

        frameObject.name = entry.name.isEmpty() ? robotArmFrameKindLabel(entry.kind) : entry.name;

        frameObject.side = RobotDataSide::Backend;

        frameObject.kind = RobotDataKind::RuntimeObject;

        frameObject.parentId = programObjectId(deviceId);

        frameObject.metadata.insert(QStringLiteral("frameKind"), static_cast<int>(entry.kind));

        frameObject.metadata.insert(QStringLiteral("controllerIndex"), entry.controllerIndex);

        frameObject.metadata.insert(QStringLiteral("frameEntryId"), entry.id);

        frameObject.metadata.insert(RobotDataMetadataKey::order(), frameOrder++);

        manager->upsertObject(frameObject);

        activeFrameIds.insert(frameObject.id);

    }



    const QList<RobotDataObject> frameChildren = manager->childObjects(programObjectId(deviceId));

    for (const RobotDataObject& child : frameChildren)

    {

        if (child.id.startsWith(QStringLiteral("__backend_frame_")) && !activeFrameIds.contains(child.id))

        {

            manager->removeObject(child.id);

        }

    }

}



void RobotDeviceProgramData::syncProgramSet(

    RobotDataManager* manager,

    const QString& deviceId,

    const QString& armDisplayName,

    const RobotArmProgramSet& programSet,

    const RobotArmFrameSet* frameSet)

{

    if (!manager || deviceId.isEmpty())

    {

        return;

    }



    const DataManagerBatchGuard batch(manager);

    const QString armId = armObjectId(deviceId);

    if (!manager->objectById(armId).isValid())

    {

        return;

    }



    const QString programId = programObjectId(deviceId);

    const RobotArmProgramEntry* activeEntry = programSet.findEntry(programSet.activeProgramId());

    const RobotRobotProgram& activeProgram = activeEntry ? activeEntry->program : RobotRobotProgram{};



    RobotDataObject programObject;

    programObject.id = programId;

    programObject.name = QStringLiteral("程序");

    programObject.side = RobotDataSide::Backend;

    programObject.kind = RobotDataKind::RobotProgram;

    programObject.parentId = armId;

    programObject.metadata.insert(QString::fromLatin1(kMetaArmDeviceId), deviceId);

    programObject.metadata.insert(metaInstructionCountKey(), activeProgram.instructionCount());

    programObject.metadata.insert(QString::fromLatin1(kMetaActiveProgramId), programSet.activeProgramId());

    const RobotArmFrameSet& bundleFrameSet =

        frameSet ? *frameSet : RobotArmFrameSet::createDefault();

    const QString bundleJson = serializeArmProgramBundle(programSet, bundleFrameSet);

    programObject.metadata.insert(QString::fromLatin1(kMetaProgramSet), bundleJson);

    programObject.metadata.insert(QString::fromLatin1(kMetaInstructions), bundleJson);

    programObject.metadata.insert(RobotDataMetadataKey::order(), 0);

    if (!armDisplayName.isEmpty())

    {

        programObject.metadata.insert(QStringLiteral("所属机械臂"), armDisplayName);

    }

    if (activeEntry)

    {

        programObject.metadata.insert(QString::fromLatin1(kMetaProgramId), activeEntry->id);

        programObject.metadata.insert(QString::fromLatin1(kMetaProgramName), activeEntry->name);

    }

    manager->upsertObject(programObject);



    QSet<QString> activeIds;

    activeIds.insert(programId);



    int entryOrder = 0;

    for (const RobotArmProgramEntry& entry : programSet.programs())

    {

        RobotDataObject entryObject;

        entryObject.id = programEntryObjectId(deviceId, entry.id);

        entryObject.name = entry.name.isEmpty() ? QStringLiteral("程序") : entry.name;

        entryObject.side = RobotDataSide::Backend;

        entryObject.kind = RobotDataKind::RobotProgram;

        entryObject.parentId = programId;

        entryObject.metadata.insert(RobotDataMetadataKey::order(), entryOrder++);

        entryObject.metadata.insert(

            metaInstructionCountKey(),

            entry.program.instructionCount());

        manager->upsertObject(entryObject);

        activeIds.insert(entryObject.id);

        syncProgramEntryTree(manager, deviceId, entry.id, entry.program, activeIds);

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



bool RobotDeviceProgramData::loadArmProgramDataFromDataManager(

    RobotDataManager* manager,

    const QString& deviceId,

    RobotArmProgramSet& outProgramSet,

    RobotArmFrameSet& outFrameSet,

    QString* errorMessage)

{

    outProgramSet = RobotArmProgramSet::createDefault();

    outFrameSet = RobotArmFrameSet::createDefault();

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



    const QString programSetJson = programObject.metadata.value(QString::fromLatin1(kMetaProgramSet)).toString();

    if (!programSetJson.isEmpty())

    {

        return deserializeArmProgramBundle(programSetJson, outProgramSet, outFrameSet, errorMessage);

    }



    const QString instructionsMeta = programObject.metadata.value(QString::fromLatin1(kMetaInstructions)).toString();

    if (instructionsMeta.trimmed().isEmpty())

    {

        return true;

    }



    QJsonParseError parseError;

    const QJsonDocument document = QJsonDocument::fromJson(instructionsMeta.toUtf8(), &parseError);

    if (parseError.error != QJsonParseError::NoError)

    {

        if (errorMessage)

        {

            *errorMessage = QStringLiteral("程序 JSON 解析失败: %1").arg(parseError.errorString());

        }

        return false;

    }



    if (document.isObject())

    {

        return deserializeArmProgramBundle(instructionsMeta, outProgramSet, outFrameSet, errorMessage);

    }



    if (!deserializeLegacyProgram(instructionsMeta, outProgramSet, errorMessage))

    {

        return false;

    }

    outFrameSet = RobotArmFrameSet::createDefault();

    return true;

}



bool RobotDeviceProgramData::loadProgramSetFromDataManager(

    RobotDataManager* manager,

    const QString& deviceId,

    RobotArmProgramSet& outProgramSet,

    QString* errorMessage)

{

    RobotArmFrameSet unusedFrameSet = RobotArmFrameSet::createDefault();

    return loadArmProgramDataFromDataManager(manager, deviceId, outProgramSet, unusedFrameSet, errorMessage);

}



bool RobotDeviceProgramData::loadProgramFromDataManager(

    RobotDataManager* manager,

    const QString& deviceId,

    RobotRobotProgram& outProgram,

    QString* errorMessage)

{

    RobotArmProgramSet programSet;

    if (!loadProgramSetFromDataManager(manager, deviceId, programSet, errorMessage))

    {

        return false;

    }

    outProgram = programSet.activeProgram();

    return true;

}



void RobotDeviceProgramData::migrateFrameSetToolsFromLegacyWorld(

    RobotArmFrameSet& frameSet,

    const Pose6d& flangeInBase)

{

    for (RobotArmFrameEntry& entry : frameSet.entries())

    {

        if (entry.kind != RobotArmFrameKind::Tool)

        {

            continue;

        }

        if (RobotArmFrameKinematics::isDefaultToolFrame(entry))

        {

            entry.poseInFlange = Pose6d{};

            entry.poseInWorld = Pose6d{};

            continue;

        }



        const bool hasLegacyWorld =

            std::abs(entry.poseInWorld.x) > 1e-12 ||

            std::abs(entry.poseInWorld.y) > 1e-12 ||

            std::abs(entry.poseInWorld.z) > 1e-12 ||

            std::abs(entry.poseInWorld.rx) > 1e-12 ||

            std::abs(entry.poseInWorld.ry) > 1e-12 ||

            std::abs(entry.poseInWorld.rz) > 1e-12;

        if (hasLegacyWorld)

        {

            entry.poseInFlange = RobotArmFrameKinematics::migrateToolPoseWorldToFlange(

                entry.poseInWorld,

                flangeInBase);

            entry.poseInWorld = Pose6d{};

        }

    }

}



void RobotDeviceProgramData::migrateProgramSetMotionTargets(

    RobotArmProgramSet& programSet,

    const RobotArmFrameSet& frameSet,

    const Pose6d& flangeInBase)

{

    const RobotArmFrameEntry* userFrame = frameSet.findEntry(frameSet.activeUserFrameId());

    const RobotArmFrameEntry* toolFrame = frameSet.findEntry(frameSet.activeToolFrameId());

    if (!userFrame || !toolFrame)

    {

        return;

    }



    Q_UNUSED(flangeInBase);

    for (RobotArmProgramEntry& entry : programSet.programs())

    {

        for (RobotProgramNode& root : entry.program.roots())

        {

            migrateInstructionNodeTargets(root, *userFrame, *toolFrame, flangeInBase);

        }

    }

}



void RobotDeviceProgramData::migrateArmProgramBundle(

    RobotArmProgramSet& programSet,

    RobotArmFrameSet& frameSet,

    const Pose6d& flangeInBase)

{

    migrateFrameSetToolsFromLegacyWorld(frameSet, flangeInBase);

    migrateProgramSetMotionTargets(programSet, frameSet, flangeInBase);

}

