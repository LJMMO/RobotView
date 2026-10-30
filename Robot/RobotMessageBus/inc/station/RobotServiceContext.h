#ifndef _ROBOTMESSAGEBUS_SERVICE_CONTEXT_H_
#define _ROBOTMESSAGEBUS_SERVICE_CONTEXT_H_
#include "RobotExport.h"

#include <QString>

class RobotApplicationState;
class RobotDataManager;
class RobotMessageBus;
class RobotPropertyPayload;
class RobotUndoManager;
class RobotArmService;
class RobotProgramService;
class RobotFrameService;
class RobotWaypointService;
class RobotCommService;
class RobotSimulationService;
class RobotSceneService;
class RobotViewportService;
class RobotTpStrategyService;

/// 信息站 dispatch 共享上下文：注入总线、撤销栈、数据管理器与各后端 Service。
class ROBOTMESSAGEBUS_API RobotServiceContext
{
public:
    RobotMessageBus* bus() const { return bus_; }
    RobotUndoManager* undoManager() const { return undoManager_; }
    RobotDataManager* dataManager() const { return dataManager_; }
    RobotApplicationState* applicationState() const { return applicationState_; }

    RobotArmService* armService() const { return armService_; }
    RobotProgramService* programService() const { return programService_; }
    RobotFrameService* frameService() const { return frameService_; }
    RobotWaypointService* waypointService() const { return waypointService_; }
    RobotCommService* commService() const { return commService_; }
    RobotSimulationService* simulationService() const { return simulationService_; }
    RobotSceneService* sceneService() const { return sceneService_; }
    RobotViewportService* viewportService() const { return viewportService_; }
    RobotTpStrategyService* tpStrategyService() const { return tpStrategyService_; }

    void setBus(RobotMessageBus* bus) { bus_ = bus; }
    void setUndoManager(RobotUndoManager* manager) { undoManager_ = manager; }
    void setDataManager(RobotDataManager* manager) { dataManager_ = manager; }
    void setApplicationState(RobotApplicationState* state) { applicationState_ = state; }

    void setArmService(RobotArmService* service) { armService_ = service; }
    void setProgramService(RobotProgramService* service) { programService_ = service; }
    void setFrameService(RobotFrameService* service) { frameService_ = service; }
    void setWaypointService(RobotWaypointService* service) { waypointService_ = service; }
    void setCommService(RobotCommService* service) { commService_ = service; }
    void setSimulationService(RobotSimulationService* service) { simulationService_ = service; }
    void setSceneService(RobotSceneService* service) { sceneService_ = service; }
    void setViewportService(RobotViewportService* service) { viewportService_ = service; }
    void setTpStrategyService(RobotTpStrategyService* service) { tpStrategyService_ = service; }

    void publishTopic(
        const QString& topic,
        const QString& sourceModuleId,
        const RobotPropertyPayload& payload) const;

private:
    RobotMessageBus* bus_ = nullptr;
    RobotUndoManager* undoManager_ = nullptr;
    RobotDataManager* dataManager_ = nullptr;
    RobotApplicationState* applicationState_ = nullptr;
    RobotArmService* armService_ = nullptr;
    RobotProgramService* programService_ = nullptr;
    RobotFrameService* frameService_ = nullptr;
    RobotWaypointService* waypointService_ = nullptr;
    RobotCommService* commService_ = nullptr;
    RobotSimulationService* simulationService_ = nullptr;
    RobotSceneService* sceneService_ = nullptr;
    RobotViewportService* viewportService_ = nullptr;
    RobotTpStrategyService* tpStrategyService_ = nullptr;
};

#endif
