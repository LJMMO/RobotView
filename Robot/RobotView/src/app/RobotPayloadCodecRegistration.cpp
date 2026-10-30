#include "app/RobotPayloadCodecRegistration.h"



#include "msg/RobotPayloadCodec.h"

#include "msg/RobotUndoTypes.h"



#include "comm/RobotCommTypes.h"

#include "io/RobotJunProject.h"

#include "model/RobotWorldFloorGrid.h"

#include "simulation/RobotArmFrameSet.h"

#include "simulation/RobotMotionInstruction.h"

#include "ui/RobotDeviceProgramData.h"

#include "ui/osg/RobotOsgModelInfo.h"

#include "events/RobotProgramEvents.h"

#include "events/RobotDataEvents.h"

#include "events/RobotFrameEvents.h"

#include "events/RobotSceneEvents.h"

#include "events/RobotCommandEvents.h"

#include "ui/osg/RobotViewportState.h"

#include "ui/properties/RobotSharedPropertyPayloadTypes.h"



#include <QJsonArray>

#include <QJsonObject>



namespace

{

    QJsonArray stringListToJson(const QStringList& values)

    {

        QJsonArray array;

        for (const QString& value : values)

        {

            array.append(value);

        }

        return array;

    }



    QStringList stringListFromJson(const QJsonValue& value)

    {

        QStringList values;

        const QJsonArray array = value.toArray();

        values.reserve(array.size());

        for (const QJsonValue& item : array)

        {

            values.append(item.toString());

        }

        return values;

    }



    QJsonArray doublesToJson(const std::vector<double>& values)

    {

        QJsonArray array;

        for (const double value : values)

        {

            array.append(value);

        }

        return array;

    }



    std::vector<double> doublesFromJson(const QJsonValue& value)

    {

        std::vector<double> values;

        const QJsonArray array = value.toArray();

        values.reserve(static_cast<size_t>(array.size()));

        for (const QJsonValue& item : array)

        {

            values.push_back(item.toDouble());

        }

        return values;

    }



    QJsonObject frameEntryToJson(const RobotArmFrameEntry& entry)

    {

        QJsonObject object;

        object.insert(QStringLiteral("id"), entry.id);

        object.insert(QStringLiteral("name"), entry.name);

        object.insert(QStringLiteral("kind"), static_cast<int>(entry.kind));

        object.insert(QStringLiteral("controllerIndex"), entry.controllerIndex);

        object.insert(QStringLiteral("poseInWorld"), robotJunPoseToJson(entry.poseInWorld));

        object.insert(QStringLiteral("poseInFlange"), robotJunPoseToJson(entry.poseInFlange));

        object.insert(QStringLiteral("sceneObjectId"), entry.sceneObjectId);

        object.insert(QStringLiteral("visibleInViewport"), entry.visibleInViewport);

        return object;

    }



    RobotArmFrameEntry frameEntryFromJson(const QJsonValue& value)

    {

        const QJsonObject object = value.toObject();

        RobotArmFrameEntry entry;

        entry.id = object.value(QStringLiteral("id")).toString();

        entry.name = object.value(QStringLiteral("name")).toString();

        entry.kind = static_cast<RobotArmFrameKind>(

            object.value(QStringLiteral("kind")).toInt(static_cast<int>(RobotArmFrameKind::User)));

        entry.controllerIndex = object.value(QStringLiteral("controllerIndex")).toInt();

        entry.poseInWorld = robotJunPoseFromJson(object.value(QStringLiteral("poseInWorld")).toObject());

        entry.poseInFlange = robotJunPoseFromJson(object.value(QStringLiteral("poseInFlange")).toObject());

        entry.sceneObjectId = object.value(QStringLiteral("sceneObjectId")).toString();

        entry.visibleInViewport = object.value(QStringLiteral("visibleInViewport")).toBool(true);

        return entry;

    }



    QJsonObject frameSetToJson(const RobotArmFrameSet& frameSet)

    {

        return RobotDeviceProgramData::frameSetToJson(frameSet);

    }



    RobotArmFrameSet frameSetFromJson(const QJsonValue& value)

    {

        RobotArmFrameSet frameSet = RobotArmFrameSet::createDefault();

        RobotDeviceProgramData::frameSetFromJson(value.toObject(), frameSet, nullptr);

        return frameSet;

    }



    QJsonObject armRefToJson(const RobotArmDeviceRef& ref)

    {

        QJsonObject object;

        object.insert(QStringLiteral("armId"), ref.armId);

        object.insert(QStringLiteral("armName"), ref.armName);

        object.insert(QStringLiteral("revision"), QString::number(ref.revision));

        return object;

    }



    RobotArmDeviceRef armRefFromJson(const QJsonValue& value)

    {

        const QJsonObject object = value.toObject();

        RobotArmDeviceRef ref;

        ref.armId = object.value(QStringLiteral("armId")).toString();

        ref.armName = object.value(QStringLiteral("armName")).toString();

        ref.revision = object.value(QStringLiteral("revision")).toString().toULongLong();

        return ref;

    }



    QJsonObject poseWaypointToJson(const RobotPoseWaypointData& value)

    {

        QJsonObject object;

        object.insert(QStringLiteral("id"), value.id);

        object.insert(QStringLiteral("name"), value.name);

        object.insert(QStringLiteral("pose"), robotJunPoseToJson(value.poseMm));

        object.insert(QStringLiteral("armId"), value.armId);

        return object;

    }



    RobotPoseWaypointData poseWaypointFromJson(const QJsonObject& object)

    {

        RobotPoseWaypointData value;

        value.id = object.value(QStringLiteral("id")).toString();

        value.name = object.value(QStringLiteral("name")).toString();

        value.poseMm = robotJunPoseFromJson(object.value(QStringLiteral("pose")).toObject());

        value.armId = object.value(QStringLiteral("armId")).toString();

        return value;

    }



    QJsonArray poseWaypointListToJson(const std::vector<RobotPoseWaypointData>& waypoints)

    {

        QJsonArray array;

        for (const RobotPoseWaypointData& waypoint : waypoints)

        {

            array.append(poseWaypointToJson(waypoint));

        }

        return array;

    }



    std::vector<RobotPoseWaypointData> poseWaypointListFromJson(const QJsonValue& json)

    {

        std::vector<RobotPoseWaypointData> waypoints;

        const QJsonArray array = json.toArray();

        waypoints.reserve(static_cast<size_t>(array.size()));

        for (const QJsonValue& entry : array)

        {

            waypoints.push_back(poseWaypointFromJson(entry.toObject()));

        }

        return waypoints;

    }



    void registerScalarCodecs(RobotPayloadCodec& codec)

    {

        codec.registerCodec<QString>(

            QStringLiteral("QString"),

            [](const QString& value) { return QJsonValue(value); },

            [](const QJsonValue& json) { return json.toString(); });

        codec.registerCodec<bool>(

            QStringLiteral("bool"),

            [](const bool& value) { return QJsonValue(value); },

            [](const QJsonValue& json) { return json.toBool(); });

        codec.registerCodec<int>(

            QStringLiteral("int"),

            [](const int& value) { return QJsonValue(value); },

            [](const QJsonValue& json) { return json.toInt(); });

        codec.registerCodec<double>(

            QStringLiteral("double"),

            [](const double& value) { return QJsonValue(value); },

            [](const QJsonValue& json) { return json.toDouble(); });

    }



    void registerCommCodecs(RobotPayloadCodec& codec)

    {

        codec.registerCodec<RobotCommSession>(

            QStringLiteral("RobotCommSession"),

            [](const RobotCommSession& value) { return QJsonValue(value.toJson()); },

            [](const QJsonValue& json) { return RobotCommSession::fromJson(json.toObject()); });

        codec.registerCodec<RobotPhysicalEndpoint>(

            QStringLiteral("RobotPhysicalEndpoint"),

            [](const RobotPhysicalEndpoint& value) { return QJsonValue(value.toJson()); },

            [](const QJsonValue& json) { return RobotPhysicalEndpoint::fromJson(json.toObject()); });

        codec.registerCodec<RobotVirtualSignal>(

            QStringLiteral("RobotVirtualSignal"),

            [](const RobotVirtualSignal& value) { return QJsonValue(value.toJson()); },

            [](const QJsonValue& json) { return RobotVirtualSignal::fromJson(json.toObject()); });

        codec.registerCodec<RobotSignalBinding>(

            QStringLiteral("RobotSignalBinding"),

            [](const RobotSignalBinding& value) { return QJsonValue(value.toJson()); },

            [](const QJsonValue& json) { return RobotSignalBinding::fromJson(json.toObject()); });



        codec.registerCodec<RobotPhysicalEndpointData>(

            QStringLiteral("RobotPhysicalEndpointData"),

            [](const RobotPhysicalEndpointData& value) {

                QJsonObject object;

                object.insert(QStringLiteral("endpoint"), value.endpoint.toJson());

                object.insert(QStringLiteral("sessionNames"), stringListToJson(value.sessionNames));

                object.insert(QStringLiteral("sessionIds"), stringListToJson(value.sessionIds));

                return QJsonValue(object);

            },

            [](const QJsonValue& json) {

                const QJsonObject object = json.toObject();

                RobotPhysicalEndpointData value;

                value.endpoint = RobotPhysicalEndpoint::fromJson(object.value(QStringLiteral("endpoint")).toObject());

                value.sessionNames = stringListFromJson(object.value(QStringLiteral("sessionNames")));

                value.sessionIds = stringListFromJson(object.value(QStringLiteral("sessionIds")));

                return value;

            });

        codec.registerCodec<RobotSignalBindingData>(

            QStringLiteral("RobotSignalBindingData"),

            [](const RobotSignalBindingData& value) {

                QJsonObject object;

                object.insert(QStringLiteral("binding"), value.binding.toJson());

                object.insert(QStringLiteral("virtualNames"), stringListToJson(value.virtualNames));

                object.insert(QStringLiteral("virtualIds"), stringListToJson(value.virtualIds));

                object.insert(QStringLiteral("endpointNames"), stringListToJson(value.endpointNames));

                object.insert(QStringLiteral("endpointIds"), stringListToJson(value.endpointIds));

                return QJsonValue(object);

            },

            [](const QJsonValue& json) {

                const QJsonObject object = json.toObject();

                RobotSignalBindingData value;

                value.binding = RobotSignalBinding::fromJson(object.value(QStringLiteral("binding")).toObject());

                value.virtualNames = stringListFromJson(object.value(QStringLiteral("virtualNames")));

                value.virtualIds = stringListFromJson(object.value(QStringLiteral("virtualIds")));

                value.endpointNames = stringListFromJson(object.value(QStringLiteral("endpointNames")));

                value.endpointIds = stringListFromJson(object.value(QStringLiteral("endpointIds")));

                return value;

            });

        codec.registerCodec<RobotVirtualSignalData>(

            QStringLiteral("RobotVirtualSignalData"),

            [](const RobotVirtualSignalData& value) {

                QJsonObject object;

                object.insert(QStringLiteral("signal"), value.signal.toJson());

                object.insert(QStringLiteral("armIds"), stringListToJson(value.armIds));

                object.insert(QStringLiteral("armNames"), stringListToJson(value.armNames));

                return QJsonValue(object);

            },

            [](const QJsonValue& json) {

                const QJsonObject object = json.toObject();

                RobotVirtualSignalData value;

                value.signal = RobotVirtualSignal::fromJson(object.value(QStringLiteral("signal")).toObject());

                value.armIds = stringListFromJson(object.value(QStringLiteral("armIds")));

                value.armNames = stringListFromJson(object.value(QStringLiteral("armNames")));

                return value;

            });

    }



    void registerInstructionCodecs(RobotPayloadCodec& codec)

    {

        codec.registerCodec<RobotMotionInstruction>(

            QStringLiteral("RobotMotionInstruction"),

            [](const RobotMotionInstruction& value) {

                return QJsonValue(RobotDeviceProgramData::instructionToJson(value));

            },

            [](const QJsonValue& json) {

                return RobotDeviceProgramData::instructionFromJson(json.toObject());

            });

        codec.registerCodec<RobotLogicInstructionData>(

            QStringLiteral("RobotLogicInstructionData"),

            [](const RobotLogicInstructionData& value) {

                QJsonObject object;

                object.insert(QStringLiteral("index"), value.index);

                object.insert(QStringLiteral("instruction"), RobotDeviceProgramData::instructionToJson(value.instruction));

                return QJsonValue(object);

            },

            [](const QJsonValue& json) {

                const QJsonObject object = json.toObject();

                RobotLogicInstructionData value;

                value.index = object.value(QStringLiteral("index")).toInt(-1);

                value.instruction =

                    RobotDeviceProgramData::instructionFromJson(object.value(QStringLiteral("instruction")).toObject());

                return value;

            });

        codec.registerCodec<RobotCallInstructionData>(

            QStringLiteral("RobotCallInstructionData"),

            [](const RobotCallInstructionData& value) {

                QJsonObject object;

                object.insert(QStringLiteral("index"), value.index);

                object.insert(QStringLiteral("instruction"), RobotDeviceProgramData::instructionToJson(value.instruction));

                object.insert(QStringLiteral("programIds"), stringListToJson(value.programIds));

                object.insert(QStringLiteral("programNames"), stringListToJson(value.programNames));

                return QJsonValue(object);

            },

            [](const QJsonValue& json) {

                const QJsonObject object = json.toObject();

                RobotCallInstructionData value;

                value.index = object.value(QStringLiteral("index")).toInt(-1);

                value.instruction =

                    RobotDeviceProgramData::instructionFromJson(object.value(QStringLiteral("instruction")).toObject());

                value.programIds = stringListFromJson(object.value(QStringLiteral("programIds")));

                value.programNames = stringListFromJson(object.value(QStringLiteral("programNames")));

                return value;

            });

        codec.registerCodec<RobotFrameInstructionData>(

            QStringLiteral("RobotFrameInstructionData"),

            [](const RobotFrameInstructionData& value) {

                QJsonObject object;

                object.insert(QStringLiteral("index"), value.index);

                object.insert(QStringLiteral("instruction"), RobotDeviceProgramData::instructionToJson(value.instruction));

                object.insert(QStringLiteral("frameSet"), frameSetToJson(value.frameSet));

                return QJsonValue(object);

            },

            [](const QJsonValue& json) {

                const QJsonObject object = json.toObject();

                RobotFrameInstructionData value;

                value.index = object.value(QStringLiteral("index")).toInt(-1);

                value.instruction =

                    RobotDeviceProgramData::instructionFromJson(object.value(QStringLiteral("instruction")).toObject());

                value.frameSet = frameSetFromJson(object.value(QStringLiteral("frameSet")));

                return value;

            });

        codec.registerCodec<RobotArmFrameEntry>(

            QStringLiteral("RobotArmFrameEntry"),

            [](const RobotArmFrameEntry& value) { return QJsonValue(frameEntryToJson(value)); },

            [](const QJsonValue& json) { return frameEntryFromJson(json); });

        codec.registerCodec<RobotArmFrameSet>(

            QStringLiteral("RobotArmFrameSet"),

            [](const RobotArmFrameSet& value) { return QJsonValue(frameSetToJson(value)); },

            [](const QJsonValue& json) { return frameSetFromJson(json); });

    }



    void registerDeviceCodecs(RobotPayloadCodec& codec)

    {

        codec.registerCodec<RobotArmDeviceRef>(

            QStringLiteral("RobotArmDeviceRef"),

            [](const RobotArmDeviceRef& value) { return QJsonValue(armRefToJson(value)); },

            [](const QJsonValue& json) { return armRefFromJson(json); });

        codec.registerCodec<RobotArmDeviceState>(

            QStringLiteral("RobotArmDeviceState"),

            [](const RobotArmDeviceState& value) {

                QJsonObject object;

                object.insert(QStringLiteral("arm"), armRefToJson(value.arm));

                object.insert(QStringLiteral("frameSet"), frameSetToJson(value.frameSet));

                return QJsonValue(object);

            },

            [](const QJsonValue& json) {

                const QJsonObject object = json.toObject();

                RobotArmDeviceState value;

                value.arm = armRefFromJson(object.value(QStringLiteral("arm")));

                value.frameSet = frameSetFromJson(object.value(QStringLiteral("frameSet")));

                return value;

            });

        codec.registerCodec<RobotArmJointState>(

            QStringLiteral("RobotArmJointState"),

            [](const RobotArmJointState& value) {

                QJsonObject object;

                object.insert(QStringLiteral("arm"), armRefToJson(value.arm));

                object.insert(QStringLiteral("jointValues"), doublesToJson(value.jointValues));

                object.insert(QStringLiteral("frameSet"), frameSetToJson(value.frameSet));

                return QJsonValue(object);

            },

            [](const QJsonValue& json) {

                const QJsonObject object = json.toObject();

                RobotArmJointState value;

                value.arm = armRefFromJson(object.value(QStringLiteral("arm")));

                value.jointValues = doublesFromJson(object.value(QStringLiteral("jointValues")));

                value.frameSet = frameSetFromJson(object.value(QStringLiteral("frameSet")));

                return value;

            });

        codec.registerCodec<RobotArmBasicEndEffectorUpdate>(

            QStringLiteral("RobotArmBasicEndEffectorUpdate"),

            [](const RobotArmBasicEndEffectorUpdate& value) {

                return QJsonValue(robotJunPoseToJson(value.poseMm));

            },

            [](const QJsonValue& json) {

                RobotArmBasicEndEffectorUpdate value;

                value.poseMm = robotJunPoseFromJson(json.toObject());

                return value;

            });

        codec.registerCodec<RobotPoseWaypointData>(

            QStringLiteral("RobotPoseWaypointData"),

            [](const RobotPoseWaypointData& value) {

                QJsonObject object;

                object.insert(QStringLiteral("id"), value.id);

                object.insert(QStringLiteral("name"), value.name);

                object.insert(QStringLiteral("pose"), robotJunPoseToJson(value.poseMm));

                object.insert(QStringLiteral("armId"), value.armId);

                return QJsonValue(object);

            },

            [](const QJsonValue& json) {

                const QJsonObject object = json.toObject();

                RobotPoseWaypointData value;

                value.id = object.value(QStringLiteral("id")).toString();

                value.name = object.value(QStringLiteral("name")).toString();

                value.poseMm = robotJunPoseFromJson(object.value(QStringLiteral("pose")).toObject());

                value.armId = object.value(QStringLiteral("armId")).toString();

                return value;

            });

        codec.registerCodec<RobotPoseWaypointBatch>(

            QStringLiteral("RobotPoseWaypointBatch"),

            [](const RobotPoseWaypointBatch& value) {

                QJsonObject object;

                object.insert(QStringLiteral("approach"), poseWaypointListToJson(value.approach));

                object.insert(QStringLiteral("machining"), poseWaypointListToJson(value.machining));

                object.insert(QStringLiteral("retract"), poseWaypointListToJson(value.retract));

                object.insert(QStringLiteral("remove"), value.remove);

                return QJsonValue(object);

            },

            [](const QJsonValue& json) {

                const QJsonObject object = json.toObject();

                RobotPoseWaypointBatch value;

                value.approach = poseWaypointListFromJson(object.value(QStringLiteral("approach")));

                value.machining = poseWaypointListFromJson(object.value(QStringLiteral("machining")));

                value.retract = poseWaypointListFromJson(object.value(QStringLiteral("retract")));

                value.remove = object.value(QStringLiteral("remove")).toBool();

                return value;

            });

        codec.registerCodec<RobotArmMutationSnapshot>(

            QStringLiteral("RobotArmMutationSnapshot"),

            [](const RobotArmMutationSnapshot& value) {

                QJsonObject object;

                object.insert(QStringLiteral("armId"), value.armId);

                object.insert(QStringLiteral("armState"), value.armStateJson);

                object.insert(QStringLiteral("programBundle"), value.programBundleJson);

                return QJsonValue(object);

            },

            [](const QJsonValue& json) {

                const QJsonObject object = json.toObject();

                RobotArmMutationSnapshot value;

                value.armId = object.value(QStringLiteral("armId")).toString();

                value.armStateJson = object.value(QStringLiteral("armState")).toObject();

                value.programBundleJson = object.value(QStringLiteral("programBundle")).toObject();

                return value;

            });

    }



    void registerViewerCodecs(RobotPayloadCodec& codec)

    {

        codec.registerCodec<RobotWorldFloorGridParams>(

            QStringLiteral("RobotWorldFloorGridParams"),

            [](const RobotWorldFloorGridParams& value) {

                return QJsonValue(robotJunVariantMapToJson(value.toMetadata()));

            },

            [](const QJsonValue& json) {

                return RobotWorldFloorGridParams::fromMetadata(robotJunVariantMapFromJson(json.toObject()));

            });

        codec.registerCodec<RobotOsgModelInfo>(

            QStringLiteral("RobotOsgModelInfo"),

            [](const RobotOsgModelInfo& value) {

                QJsonObject object;

                object.insert(QStringLiteral("id"), value.id);

                object.insert(QStringLiteral("name"), value.name);

                object.insert(QStringLiteral("sourcePath"), value.sourcePath);

                object.insert(QStringLiteral("kind"), static_cast<int>(value.kind));

                object.insert(QStringLiteral("positionX"), value.positionX);

                object.insert(QStringLiteral("positionY"), value.positionY);

                object.insert(QStringLiteral("positionZ"), value.positionZ);

                object.insert(QStringLiteral("rotationX"), value.rotationX);

                object.insert(QStringLiteral("rotationY"), value.rotationY);

                object.insert(QStringLiteral("rotationZ"), value.rotationZ);

                object.insert(QStringLiteral("vertexCount"), value.vertexCount);

                object.insert(QStringLiteral("triangleCount"), value.triangleCount);

                object.insert(QStringLiteral("hasEditableSolid"), value.hasEditableSolid);

                return QJsonValue(object);

            },

            [](const QJsonValue& json) {

                const QJsonObject object = json.toObject();

                RobotOsgModelInfo value;

                value.id = object.value(QStringLiteral("id")).toString();

                value.name = object.value(QStringLiteral("name")).toString();

                value.sourcePath = object.value(QStringLiteral("sourcePath")).toString();

                value.kind = static_cast<RobotOsgModelKind>(

                    object.value(QStringLiteral("kind")).toInt(static_cast<int>(RobotOsgModelKind::Unknown)));

                value.positionX = object.value(QStringLiteral("positionX")).toDouble();

                value.positionY = object.value(QStringLiteral("positionY")).toDouble();

                value.positionZ = object.value(QStringLiteral("positionZ")).toDouble();

                value.rotationX = object.value(QStringLiteral("rotationX")).toDouble();

                value.rotationY = object.value(QStringLiteral("rotationY")).toDouble();

                value.rotationZ = object.value(QStringLiteral("rotationZ")).toDouble();

                value.vertexCount = object.value(QStringLiteral("vertexCount")).toInt(-1);

                value.triangleCount = object.value(QStringLiteral("triangleCount")).toInt(-1);

                value.hasEditableSolid = object.value(QStringLiteral("hasEditableSolid")).toBool();

                return value;

            });

        codec.registerCodec<RobotViewportState>(

            QStringLiteral("RobotViewportState"),

            [](const RobotViewportState& value) {

                QJsonObject object;

                object.insert(QStringLiteral("centerX"), value.centerX);

                object.insert(QStringLiteral("centerY"), value.centerY);

                object.insert(QStringLiteral("centerZ"), value.centerZ);

                object.insert(QStringLiteral("rotationX"), value.rotationX);

                object.insert(QStringLiteral("rotationY"), value.rotationY);

                object.insert(QStringLiteral("rotationZ"), value.rotationZ);

                object.insert(QStringLiteral("rotationW"), value.rotationW);

                object.insert(QStringLiteral("distance"), value.distance);

                object.insert(QStringLiteral("valid"), value.valid);

                return QJsonValue(object);

            },

            [](const QJsonValue& json) {

                const QJsonObject object = json.toObject();

                RobotViewportState value;

                value.centerX = object.value(QStringLiteral("centerX")).toDouble();

                value.centerY = object.value(QStringLiteral("centerY")).toDouble();

                value.centerZ = object.value(QStringLiteral("centerZ")).toDouble();

                value.rotationX = object.value(QStringLiteral("rotationX")).toDouble();

                value.rotationY = object.value(QStringLiteral("rotationY")).toDouble();

                value.rotationZ = object.value(QStringLiteral("rotationZ")).toDouble();

                value.rotationW = object.value(QStringLiteral("rotationW")).toDouble(1.0);

                value.distance = object.value(QStringLiteral("distance")).toDouble(1.0);

                value.valid = object.value(QStringLiteral("valid")).toBool();

                return value;

            });

        codec.registerCodec<RobotProgramInstructionUpdatedEvent>(

            QStringLiteral("RobotProgramInstructionUpdatedEvent"),

            [](const RobotProgramInstructionUpdatedEvent& value) {

                QJsonObject object;

                object.insert(QStringLiteral("armId"), value.armId);

                object.insert(QStringLiteral("index"), value.index);

                object.insert(

                    QStringLiteral("instruction"),

                    RobotDeviceProgramData::instructionToJson(value.instruction));

                return QJsonValue(object);

            },

            [](const QJsonValue& json) {

                const QJsonObject object = json.toObject();

                RobotProgramInstructionUpdatedEvent value;

                value.armId = object.value(QStringLiteral("armId")).toString();

                value.index = object.value(QStringLiteral("index")).toInt(-1);

                value.instruction = RobotDeviceProgramData::instructionFromJson(

                    object.value(QStringLiteral("instruction")).toObject());

                return value;

            });

        codec.registerCodec<RobotDataPointCloudReadyEvent>(

            QStringLiteral("RobotDataPointCloudReadyEvent"),

            [](const RobotDataPointCloudReadyEvent& value) {

                QJsonObject object;

                object.insert(QStringLiteral("modelId"), value.modelId);

                return QJsonValue(object);

            },

            [](const QJsonValue& json) {

                RobotDataPointCloudReadyEvent value;

                value.modelId = json.toObject().value(QStringLiteral("modelId")).toString();

                return value;

            });

        codec.registerCodec<RobotCommandExportProgramRequest>(

            QStringLiteral("RobotCommandExportProgramRequest"),

            [](const RobotCommandExportProgramRequest& value) {

                QJsonObject object;

                object.insert(QStringLiteral("armId"), value.armId);

                return QJsonValue(object);

            },

            [](const QJsonValue& json) {

                RobotCommandExportProgramRequest value;

                value.armId = json.toObject().value(QStringLiteral("armId")).toString();

                return value;

            });

        codec.registerCodec<RobotArmFrameUpdatedEvent>(

            QStringLiteral("RobotArmFrameUpdatedEvent"),

            [](const RobotArmFrameUpdatedEvent& value) {

                QJsonObject object;

                object.insert(QStringLiteral("armId"), value.armId);

                object.insert(QStringLiteral("entry"), frameEntryToJson(value.entry));

                return QJsonValue(object);

            },

            [](const QJsonValue& json) {

                const QJsonObject object = json.toObject();

                RobotArmFrameUpdatedEvent value;

                value.armId = object.value(QStringLiteral("armId")).toString();

                value.entry = frameEntryFromJson(object.value(QStringLiteral("entry")));

                return value;

            });

    }

}



void robotRegisterPayloadCodecs()

{

    static bool registered = false;

    if (registered)

    {

        return;

    }

    registered = true;



    qRegisterMetaType<RobotArmMutationSnapshot>("RobotArmMutationSnapshot");

    qRegisterMetaType<RobotPoseWaypointBatch>("RobotPoseWaypointBatch");

    qRegisterMetaType<RobotViewportState>("RobotViewportState");

    qRegisterMetaType<RobotProgramInstructionUpdatedEvent>("RobotProgramInstructionUpdatedEvent");

    qRegisterMetaType<RobotDataPointCloudReadyEvent>("RobotDataPointCloudReadyEvent");

    qRegisterMetaType<RobotCommandExportProgramRequest>("RobotCommandExportProgramRequest");

    qRegisterMetaType<RobotArmFrameUpdatedEvent>("RobotArmFrameUpdatedEvent");

    qRegisterMetaType<RobotSceneFloorGridUpdatedEvent>("RobotSceneFloorGridUpdatedEvent");

    qRegisterMetaType<RobotSceneCadModelUpdatedEvent>("RobotSceneCadModelUpdatedEvent");

    qRegisterMetaType<RobotCommandTpAppendPolishingTrajectoryRequest>(

        "RobotCommandTpAppendPolishingTrajectoryRequest");

    qRegisterMetaType<RobotCommandTpPreviewPathRequest>("RobotCommandTpPreviewPathRequest");

    qRegisterMetaType<RobotCommandTpPreviewPathResult>("RobotCommandTpPreviewPathResult");

    qRegisterMetaType<RobotCommandTpCadFeaturePickRequest>("RobotCommandTpCadFeaturePickRequest");

    qRegisterMetaType<RobotCommandTpCadFeaturePicked>("RobotCommandTpCadFeaturePicked");

    qRegisterMetaType<RobotCommandHandEyeClearPointCloudRequest>(

        "RobotCommandHandEyeClearPointCloudRequest");



    RobotPayloadCodec& codec = RobotPayloadCodec::instance();

    registerScalarCodecs(codec);

    registerCommCodecs(codec);

    registerInstructionCodecs(codec);

    registerDeviceCodecs(codec);

    registerViewerCodecs(codec);

}

