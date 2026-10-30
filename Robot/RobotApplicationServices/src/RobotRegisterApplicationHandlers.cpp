#include "RobotRegisterApplicationHandlers.h"



#include "services/RobotArmService.h"

#include "services/RobotCommService.h"

#include "services/RobotFrameService.h"

#include "services/RobotProgramService.h"

#include "services/RobotSceneService.h"

#include "services/RobotSimulationService.h"

#include "services/RobotTpStrategyService.h"

#include "services/RobotViewportService.h"

#include "services/RobotWaypointService.h"

#include "station/RobotMessageHandlerRegistry.h"

#include "station/RobotServiceContext.h"

#include "ui/RobotPropertyPageIds.h"

#include "ui/properties/RobotSharedPropertyPayloadTypes.h"



#include "comm/RobotCommTypes.h"

#include "events/RobotCommandEvents.h"

#include "model/RobotWorldFloorGrid.h"

#include "msg/RobotMessageEnvelope.h"

#include "msg/RobotMessageTopics.h"

#include "msg/RobotPropertyPayload.h"



void robotRegisterApplicationHandlers(

    RobotMessageHandlerRegistry& registry,

    RobotServiceContext& context)

{

    Q_UNUSED(context);



    registry.bindTyped<RobotLogicInstructionData>(

        RobotMessageTopics::propertyCommit(RobotPropertyPageIds::LogicInstruction),

        QStringLiteral("ProgramService.commitLogicInstruction"),

        [](const RobotLogicInstructionData& data, RobotServiceContext& ctx) {

            if (RobotProgramService* service = ctx.programService())

            {

                service->commitLogicInstruction(data, ctx);

            }

        });



    registry.bindTyped<RobotCallInstructionData>(

        RobotMessageTopics::propertyCommit(RobotPropertyPageIds::CallInstruction),

        QStringLiteral("ProgramService.commitCallInstruction"),

        [](const RobotCallInstructionData& data, RobotServiceContext& ctx) {

            if (RobotProgramService* service = ctx.programService())

            {

                service->commitCallInstruction(data, ctx);

            }

        });



    registry.bindTyped<RobotFrameInstructionData>(

        RobotMessageTopics::propertyCommit(RobotPropertyPageIds::FrameInstruction),

        QStringLiteral("ProgramService.commitFrameInstruction"),

        [](const RobotFrameInstructionData& data, RobotServiceContext& ctx) {

            if (RobotProgramService* service = ctx.programService())

            {

                service->commitFrameInstruction(data, ctx);

            }

        });



    registry.bindTyped<RobotArmFrameEntry>(

        RobotMessageTopics::propertyCommit(RobotPropertyPageIds::ArmFrame),

        QStringLiteral("FrameService.commitArmFrame"),

        [](const RobotArmFrameEntry& entry, RobotServiceContext& ctx) {

            if (RobotFrameService* service = ctx.frameService())

            {

                service->commitArmFrame(entry, ctx);

            }

        });



    registry.bindTyped<RobotCommSession>(

        RobotMessageTopics::propertyCommit(RobotPropertyPageIds::CommSession),

        QStringLiteral("CommService.commitCommSession"),

        [](const RobotCommSession& session, RobotServiceContext& ctx) {

            if (RobotCommService* service = ctx.commService())

            {

                service->commitCommSession(session, ctx);

            }

        });



    registry.bindTyped<RobotPhysicalEndpoint>(

        RobotMessageTopics::propertyCommit(RobotPropertyPageIds::PhysicalEndpoint),

        QStringLiteral("CommService.commitPhysicalEndpoint"),

        [](const RobotPhysicalEndpoint& endpoint, RobotServiceContext& ctx) {

            if (RobotCommService* service = ctx.commService())

            {

                service->commitPhysicalEndpoint(endpoint, ctx);

            }

        });



    registry.bindTyped<RobotSignalBinding>(

        RobotMessageTopics::propertyCommit(RobotPropertyPageIds::SignalBinding),

        QStringLiteral("CommService.commitSignalBinding"),

        [](const RobotSignalBinding& binding, RobotServiceContext& ctx) {

            if (RobotCommService* service = ctx.commService())

            {

                service->commitSignalBinding(binding, ctx);

            }

        });



    registry.bindTyped<RobotVirtualSignalData>(

        RobotMessageTopics::propertyCommit(RobotPropertyPageIds::VirtualSignal),

        QStringLiteral("CommService.commitVirtualSignal"),

        [](const RobotVirtualSignalData& data, RobotServiceContext& ctx) {

            if (RobotCommService* service = ctx.commService())

            {

                service->commitVirtualSignal(data, ctx);

            }

        });



    registry.bindTyped<RobotWorldFloorGridParams>(

        RobotMessageTopics::propertyCommit(RobotPropertyPageIds::FloorGrid),

        QStringLiteral("SceneService.commitFloorGrid"),

        [](const RobotWorldFloorGridParams& params, RobotServiceContext& ctx) {

            if (RobotSceneService* service = ctx.sceneService())

            {

                service->commitFloorGrid(params, ctx);

            }

        });



    registry.bind(

        RobotMessageTopics::propertyCommit(RobotPropertyPageIds::CadModel),

        QStringLiteral("SceneService.commitCadModel"),

        [](const RobotMessageEnvelope& envelope, RobotServiceContext& ctx) {

            if (RobotSceneService* service = ctx.sceneService())

            {

                service->commitCadModel(envelope.payload, ctx);

            }

        });



    registry.bindTyped<RobotPoseWaypointData>(

        RobotMessageTopics::propertyCommit(RobotPropertyPageIds::PoseWaypoint),

        QStringLiteral("SceneService.commitPoseWaypointProps"),

        [](const RobotPoseWaypointData& data, RobotServiceContext& ctx) {

            if (RobotSceneService* service = ctx.sceneService())

            {

                service->commitPoseWaypointProps(data, ctx);

            }

        });



    registry.bindTyped<RobotPoseWaypointBatch>(

        RobotMessageTopics::PoseWaypointBatchAdded(),

        QStringLiteral("WaypointService.handleBatchAdded"),

        [](const RobotPoseWaypointBatch& batch, RobotServiceContext& ctx) {

            if (RobotWaypointService* service = ctx.waypointService())

            {

                service->handleBatchAdded(batch, ctx);

            }

        });



    registry.bindTyped<RobotPoseWaypointBatch>(

        RobotMessageTopics::PoseWaypointBatchRemoved(),

        QStringLiteral("WaypointService.handleBatchRemoved"),

        [](const RobotPoseWaypointBatch& batch, RobotServiceContext& ctx) {

            if (RobotWaypointService* service = ctx.waypointService())

            {

                service->handleBatchRemoved(batch, ctx);

            }

        });



    registry.bindTyped<RobotPoseWaypointData>(

        RobotMessageTopics::PoseWaypointAdded(),

        QStringLiteral("WaypointService.handleAdded"),

        [](const RobotPoseWaypointData& data, RobotServiceContext& ctx) {

            if (RobotWaypointService* service = ctx.waypointService())

            {

                service->handleAdded(data, ctx);

            }

        });



    registry.bindTyped<QString>(

        RobotMessageTopics::PoseWaypointRemoved(),

        QStringLiteral("WaypointService.handleRemoved"),

        [](const QString& id, RobotServiceContext& ctx) {

            if (RobotWaypointService* service = ctx.waypointService())

            {

                service->handleRemoved(id, ctx);

            }

        });



    registry.bindTyped<RobotPoseWaypointData>(

        RobotMessageTopics::PoseWaypointTransformed(),

        QStringLiteral("WaypointService.handleTransformed"),

        [](const RobotPoseWaypointData& data, RobotServiceContext& ctx) {

            if (RobotWaypointService* service = ctx.waypointService())

            {

                service->handleTransformed(data, ctx);

            }

        });



    registry.bind(

        RobotMessageTopics::ViewportChanged(),

        QStringLiteral("ViewportService.commitViewportChanged"),

        [](const RobotMessageEnvelope& envelope, RobotServiceContext& ctx) {

            if (RobotViewportService* service = ctx.viewportService())

            {

                service->commitViewportChanged(envelope.payload, ctx);

            }

        });



    registry.bindTyped<RobotArmJointState>(

        RobotMessageTopics::armTopicAny(RobotMessageTopics::ArmJointsEdited()),

        QStringLiteral("ArmService.commitJointState"),

        [](const RobotArmJointState& state, RobotServiceContext& ctx) {

            if (RobotArmService* service = ctx.armService())

            {

                service->commitJointState(state, ctx);

            }

        });



    registry.bindTyped<RobotCommandTpAppendPolishingTrajectoryRequest>(

        RobotMessageTopics::CommandTpAppendPolishingTrajectoryRequest(),

        QStringLiteral("TpStrategyService.appendPolishingTrajectory"),

        [](const RobotCommandTpAppendPolishingTrajectoryRequest& request, RobotServiceContext& ctx) {

            if (RobotTpStrategyService* service = ctx.tpStrategyService())

            {

                service->appendPolishingTrajectory(

                    request.approachMm,

                    request.machiningMm,

                    request.retractMm,

                    ctx);

            }

        });



    registry.bindTyped<RobotCommandTpPreviewPathRequest>(

        RobotMessageTopics::CommandTpPreviewPathRequest(),

        QStringLiteral("TpStrategyService.previewPath"),

        [](const RobotCommandTpPreviewPathRequest& request, RobotServiceContext& ctx) {

            if (RobotTpStrategyService* service = ctx.tpStrategyService())

            {

                service->previewPath(

                    request.posesMm,

                    request.showAxisX,

                    request.showAxisY,

                    request.showAxisZ,

                    request.showPathLines,

                    ctx);

            }

        });



    registry.bind(

        RobotMessageTopics::ProgramPlay(),

        QStringLiteral("SimulationService.play"),

        [](const RobotMessageEnvelope&, RobotServiceContext& ctx) {

            if (RobotSimulationService* service = ctx.simulationService())

            {

                service->handlePlay(ctx);

            }

        });

    registry.bind(

        RobotMessageTopics::ProgramPause(),

        QStringLiteral("SimulationService.pause"),

        [](const RobotMessageEnvelope&, RobotServiceContext& ctx) {

            if (RobotSimulationService* service = ctx.simulationService())

            {

                service->handlePause(ctx);

            }

        });

    registry.bind(

        RobotMessageTopics::ProgramStop(),

        QStringLiteral("SimulationService.stop"),

        [](const RobotMessageEnvelope&, RobotServiceContext& ctx) {

            if (RobotSimulationService* service = ctx.simulationService())

            {

                service->handleStop(ctx);

            }

        });

    registry.bindTyped<double>(

        RobotMessageTopics::ProgramSpeed(),

        QStringLiteral("SimulationService.speed"),

        [](double speed, RobotServiceContext& ctx) {

            if (RobotSimulationService* service = ctx.simulationService())

            {

                service->handleSpeed(speed, ctx);

            }

        });

}

