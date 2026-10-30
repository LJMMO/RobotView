#include "app/RobotMessageStationBundle.h"







#include "app/RobotDocumentContext.h"







#include "RobotRegisterApplicationHandlers.h"



#include "RobotApplicationState.h"



#include "core/RobotTypes.h"



#include "io/RobotAppLogger.h"



#include "msg/RobotMessageBridge.h"



#include "msg/RobotMessageBus.h"



#include "msg/RobotNngMessageTransport.h"



#include "services/RobotArmService.h"



#include "services/RobotCommService.h"



#include "services/RobotFrameService.h"



#include "services/RobotProgramService.h"



#include "services/RobotSceneService.h"



#include "services/RobotSimulationService.h"



#include "services/RobotTpStrategyService.h"



#include "services/RobotViewportService.h"



#include "services/RobotWaypointService.h"



#include "station/RobotMessageStation.h"



#include "ui/RobotDeviceLibraryModule.h"



#include "ui/RobotModelViewerModule.h"







#include <QMainWindow>



#include <QObject>







struct RobotMessageStationBundle::Impl



{



    std::unique_ptr<RobotNngMessageTransport> messageTransport;



    std::unique_ptr<RobotMessageBridge> messageBridge;



    std::unique_ptr<RobotMessageStation> messageStation;



    std::unique_ptr<RobotArmService> armService;



    std::unique_ptr<RobotProgramService> programService;



    std::unique_ptr<RobotFrameService> frameService;



    std::unique_ptr<RobotWaypointService> waypointService;



    std::unique_ptr<RobotCommService> commService;



    std::unique_ptr<RobotSimulationService> simulationService;



    std::unique_ptr<RobotSceneService> sceneService;



    std::unique_ptr<RobotViewportService> viewportService;



    std::unique_ptr<RobotTpStrategyService> tpStrategyService;



};







RobotMessageStationBundle::RobotMessageStationBundle()



    : impl_(std::make_unique<Impl>())



{



}







RobotMessageStationBundle::~RobotMessageStationBundle() = default;







void RobotMessageStationBundle::setupTransport(



    const RobotDocumentContext& context,



    const QString& documentId)



{



    const QString publishAddress =



        QString::fromLocal8Bit(qgetenv("ROBOT_BUS_PUBLISH_URL")).trimmed();



    const QString subscribeAddresses =



        QString::fromLocal8Bit(qgetenv("ROBOT_BUS_SUBSCRIBE_URLS")).trimmed();



    if (publishAddress.isEmpty() && subscribeAddresses.isEmpty())



    {



        return;



    }







    impl_->messageTransport = std::make_unique<RobotNngMessageTransport>(documentId, context.window());



    impl_->messageTransport->setPublishAddress(publishAddress);



    impl_->messageTransport->setSubscribeAddresses(



        subscribeAddresses.split(QLatin1Char(';'), Qt::SkipEmptyParts));







    impl_->messageBridge = std::make_unique<RobotMessageBridge>(context.window());



    QString errorMessage;



    if (!impl_->messageBridge->attach(context.messageBus(), impl_->messageTransport.get(), &errorMessage))



    {



        RobotAppLogger::instance().error(



            QObject::tr("消息总线跨进程链路启动失败：%1").arg(errorMessage));



        return;



    }



    QObject::connect(



        impl_->messageBridge.get(),



        &RobotMessageBridge::bridgeError,



        context.window(),



        [](const QString& message) { RobotAppLogger::instance().error(message); });



    RobotAppLogger::instance().info(



        QObject::tr("消息总线跨进程链路已启动。发布 %1，订阅 %2")



            .arg(publishAddress.isEmpty() ? QObject::tr("（无）") : publishAddress)



            .arg(subscribeAddresses.isEmpty() ? QObject::tr("（无）") : subscribeAddresses));



}







void RobotMessageStationBundle::setupStation(const RobotDocumentContext& context)



{



    if (!context.messageBus() || !context.deviceLibraryModule() || !context.applicationState())



    {



        return;



    }







    impl_->messageStation = std::make_unique<RobotMessageStation>(context.window());



    impl_->messageStation->setBus(context.messageBus());



    impl_->messageStation->setUndoManager(context.undoManager());



    if (context.modelViewerModule())



    {



        impl_->messageStation->setPropertyCommitBaselineProvider(



            [context](const QString& pageId) {



                return context.modelViewerModule()->propertyCommitBaseline(pageId);



            });



    }



    impl_->messageStation->setActiveArmIdProvider([context]() { return context.activeArmId(); });







    impl_->armService = std::make_unique<RobotArmService>();



    impl_->programService = std::make_unique<RobotProgramService>();



    impl_->frameService = std::make_unique<RobotFrameService>();



    impl_->waypointService = std::make_unique<RobotWaypointService>();



    impl_->commService = std::make_unique<RobotCommService>();



    impl_->simulationService = std::make_unique<RobotSimulationService>();



    impl_->sceneService = std::make_unique<RobotSceneService>();



    impl_->viewportService = std::make_unique<RobotViewportService>();



    impl_->tpStrategyService = std::make_unique<RobotTpStrategyService>();







    impl_->armService->setApplicationState(context.applicationState());



    impl_->programService->setApplicationState(context.applicationState());



    impl_->frameService->setApplicationState(context.applicationState());



    impl_->commService->setApplicationState(context.applicationState());



    impl_->armService->setActiveArmIdProvider([context]() { return context.activeArmId(); });







    context.deviceLibraryModule()->configureSimulationService(impl_->simulationService.get());







    impl_->tpStrategyService->setAppendPolishingHandler(



        [context](



            const std::vector<Pose6d>& approachMm,



            const std::vector<Pose6d>& machiningMm,



            const std::vector<Pose6d>& retractMm,



            QString* errorMessage) {



            if (!context.deviceLibraryModule())



            {



                return false;



            }



            return context.deviceLibraryModule()->appendPolishingTrajectory(



                       approachMm,



                       machiningMm,



                       retractMm,



                       errorMessage)



                >= 0;



        });







    RobotServiceContext& serviceContext = impl_->messageStation->serviceContext();



    serviceContext.setDataManager(context.dataManager());



    serviceContext.setApplicationState(context.applicationState());



    serviceContext.setArmService(impl_->armService.get());



    serviceContext.setProgramService(impl_->programService.get());



    serviceContext.setFrameService(impl_->frameService.get());



    serviceContext.setWaypointService(impl_->waypointService.get());



    serviceContext.setCommService(impl_->commService.get());



    serviceContext.setSimulationService(impl_->simulationService.get());



    serviceContext.setSceneService(impl_->sceneService.get());



    serviceContext.setViewportService(impl_->viewportService.get());



    serviceContext.setTpStrategyService(impl_->tpStrategyService.get());







    robotRegisterApplicationHandlers(impl_->messageStation->registry(), serviceContext);



    impl_->messageStation->attachDispatch();



}



