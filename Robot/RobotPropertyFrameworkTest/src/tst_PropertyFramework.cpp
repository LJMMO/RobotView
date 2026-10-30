#include "tst_PropertyFrameworkTests.h"



#include "ui/RobotPropertyPageIds.h"

#include "ui/RobotPropertyPagesInit.h"

#include "ui/RobotDeviceProgramData.h"

#include "msg/RobotMessageBridge.h"

#include "msg/RobotMessageBus.h"

#include "msg/RobotMessageTopics.h"

#include "msg/RobotUndoManager.h"

#include "msg/RobotUndoTypes.h"

#include "msg/RobotMessageTransport.h"

#include "msg/RobotNngMessageTransport.h"

#include "msg/RobotPayloadCodec.h"

#include "msg/RobotPropertyPayload.h"

#include "ui/properties/RobotEmptyPropertyPage.h"

#include "ui/properties/RobotPropertyPage.h"

#include "ui/properties/RobotPropertyPageRegistry.h"

#include "ui/RobotOsgModelPropertiesPanel.h"



#include "station/RobotMessageHandlerRegistry.h"

#include "station/RobotServiceContext.h"



#include "RobotRegisterApplicationHandlers.h"

#include "events/RobotProgramEvents.h"

#include "services/RobotArmService.h"

#include "RobotApplicationState.h"

#include "services/RobotProgramMutation.h"

#include "services/RobotProgramService.h"

#include "services/RobotSceneService.h"

#include "services/RobotTpStrategyService.h"

#include "services/RobotWaypointService.h"



#include "events/RobotCommandEvents.h"

#include "events/RobotSceneEvents.h"



#include "simulation/RobotMotionInstruction.h"

#include "simulation/RobotRobotProgram.h"



#include <QApplication>

#include <QDir>

#include <QElapsedTimer>

#include <QStackedWidget>

#include <QTemporaryDir>

#include <QThread>

#include <QVector>

#include <QtTest>



#include <atomic>



namespace

{

    /// 测试用：把地板网格参数登记成可序列化载荷。真实注册目录在 RobotView 里，

    /// 测试进程不链接外壳，因此这里只登记本文件需要的一种。

    void registerFloorGridCodec()

    {

        static const bool registered = []() {

            RobotPayloadCodec::instance().registerCodec<RobotWorldFloorGridParams>(

                QStringLiteral("RobotWorldFloorGridParams"),

                [](const RobotWorldFloorGridParams& value) {

                    QJsonObject object;

                    object.insert(QStringLiteral("cellSizeMm"), value.cellSizeMm);

                    return QJsonValue(object);

                },

                [](const QJsonValue& json) {

                    RobotWorldFloorGridParams value;

                    value.cellSizeMm = json.toObject().value(QStringLiteral("cellSizeMm")).toDouble();

                    return value;

                });

            return true;

        }();

        Q_UNUSED(registered);

    }



    RobotPropertyPayload floorGridPayload(double cellSizeMm)

    {

        RobotWorldFloorGridParams params;

        params.cellSizeMm = cellSizeMm;

        return RobotPropertyPayload::make(RobotPropertyPageIds::FloorGrid, params);

    }



    void registerLogicInstructionCodecs()

    {

        static const bool registered = []() {

            qRegisterMetaType<RobotLogicInstructionData>("RobotLogicInstructionData");

            qRegisterMetaType<RobotProgramInstructionUpdatedEvent>("RobotProgramInstructionUpdatedEvent");

            RobotPayloadCodec& codec = RobotPayloadCodec::instance();

            codec.registerCodec<RobotLogicInstructionData>(

                QStringLiteral("RobotLogicInstructionData"),

                [](const RobotLogicInstructionData& value) {

                    QJsonObject object;

                    object.insert(QStringLiteral("index"), value.index);

                    object.insert(

                        QStringLiteral("instruction"),

                        RobotDeviceProgramData::instructionToJson(value.instruction));

                    return QJsonValue(object);

                },

                [](const QJsonValue& json) {

                    const QJsonObject object = json.toObject();

                    RobotLogicInstructionData value;

                    value.index = object.value(QStringLiteral("index")).toInt(-1);

                    value.instruction = RobotDeviceProgramData::instructionFromJson(

                        object.value(QStringLiteral("instruction")).toObject());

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

            return true;

        }();

        Q_UNUSED(registered);

    }

}



void TestPropertyPageRegistry::duplicateRegistrationRejected()

{

    auto& registry = RobotPropertyPageRegistry::instance();

    const bool first = registry.registerPage(

        QStringLiteral("__test_page__"),

        [](QWidget* parent) { return new RobotEmptyPropertyPage(parent); });

    const bool second = registry.registerPage(

        QStringLiteral("__test_page__"),

        [](QWidget* parent) { return new RobotEmptyPropertyPage(parent); });

    QVERIFY(first);

    QVERIFY(!second);

}



void TestPropertyPageRegistry::unknownPageReturnsNull()

{

    auto* page = RobotPropertyPageRegistry::instance().create(QStringLiteral("__missing_page__"), nullptr);

    QVERIFY(page == nullptr);

}



void TestPropertyPageRegistry::emptyPageRegisteredAfterInit()

{

    robotInitPropertyPanel();

    QVERIFY(RobotPropertyPageRegistry::instance().contains(RobotPropertyPageIds::Empty));

}



void TestPropertiesPanel::showSelectionLoadsRegisteredPage()

{

    robotInitPropertyPanel();

    RobotOsgModelPropertiesPanel panel;

    RobotWorldFloorGridParams params;

    params.cellSizeMm = 500.0;



    panel.showSelection(RobotPropertyPayload::make(RobotPropertyPageIds::FloorGrid, params));



    auto* stack = panel.findChild<QStackedWidget*>();

    QVERIFY(stack != nullptr);

    auto* current = qobject_cast<RobotPropertyPage*>(stack->currentWidget());

    QVERIFY(current != nullptr);

    QCOMPARE(current->pageId(), RobotPropertyPageIds::FloorGrid);



    panel.clearSelection();

    current = qobject_cast<RobotPropertyPage*>(stack->currentWidget());

    QVERIFY(current != nullptr);

    QCOMPARE(current->pageId(), RobotPropertyPageIds::Empty);

}



void TestMessageBus::typedSubscribeInvokesHandler()

{

    RobotMessageBus bus;

    bool handled = false;

    bus.subscribeTyped<RobotWorldFloorGridParams>(

        RobotMessageTopics::propertyCommit(RobotPropertyPageIds::FloorGrid),

        [&handled](const RobotWorldFloorGridParams& params) {

            handled = true;

            QCOMPARE(params.cellSizeMm, 1000.0);

        });



    RobotWorldFloorGridParams params;

    params.cellSizeMm = 1000.0;

    bus.publish(

        RobotMessageTopics::propertyCommit(RobotPropertyPageIds::FloorGrid),

        QStringLiteral("modelViewer"),

        RobotPropertyPayload::make(RobotPropertyPageIds::FloorGrid, params));

    QVERIFY(handled);

}



void TestMessageBus::typedSubscribeIgnoresMismatchedPayload()

{

    RobotMessageBus bus;

    bool handled = false;

    bus.subscribeTyped<RobotWorldFloorGridParams>(

        RobotMessageTopics::propertyCommit(RobotPropertyPageIds::FloorGrid),

        [&handled](const RobotWorldFloorGridParams&) { handled = true; });



    // topic 命中但载荷类型不符时不得回调，否则会读到默认构造的假数据。

    bus.publish(

        RobotMessageTopics::propertyCommit(RobotPropertyPageIds::FloorGrid),

        QStringLiteral("modelViewer"),

        RobotPropertyPayload::make(RobotPropertyPageIds::FloorGrid, QStringLiteral("wrong type")));

    QVERIFY(!handled);

}



void TestMessageBus::publishFillsEnvelopeMetadata()

{

    RobotMessageBus bus;

    QVector<RobotMessageEnvelope> seen;

    bus.subscribe(

        RobotMessageTopics::propertySelectAny(),

        [&seen](const RobotMessageEnvelope& envelope) { seen.append(envelope); });



    const QString topic = RobotMessageTopics::propertySelect(RobotPropertyPageIds::Empty);

    bus.publish(topic, QStringLiteral("deviceLibrary"), RobotPropertyPayload::make(RobotPropertyPageIds::Empty, QString()));

    bus.publish(topic, QStringLiteral("deviceLibrary"), RobotPropertyPayload::make(RobotPropertyPageIds::Empty, QString()));



    QCOMPARE(seen.size(), 2);

    QCOMPARE(seen.at(0).sourceModuleId, QStringLiteral("deviceLibrary"));

    QCOMPARE(seen.at(0).payload.pageId(), RobotPropertyPageIds::Empty);

    QCOMPARE(seen.at(0).schemaVersion, quint16(1));

    QVERIFY(seen.at(0).tsUtcNs > 0);

    // seq 必须单调递增，跨进程桥接依赖它检测丢包与乱序。

    QVERIFY(seen.at(1).seq > seen.at(0).seq);

}



void TestMessageBus::topicWildcardMatching()

{

    QVERIFY(RobotMessageBus::topicMatches(QStringLiteral("property/select/*"), QStringLiteral("property/select/armBasic")));

    QVERIFY(RobotMessageBus::topicMatches(QStringLiteral("#"), QStringLiteral("device/arm/a1/updated")));

    QVERIFY(RobotMessageBus::topicMatches(QStringLiteral("device/arm/#"), QStringLiteral("device/arm/a1/updated")));

    QVERIFY(RobotMessageBus::topicMatches(QStringLiteral("device/*/a1/updated"), QStringLiteral("device/arm/a1/updated")));



    // '*' 只匹配单段，不得跨越 '/'。

    QVERIFY(!RobotMessageBus::topicMatches(QStringLiteral("property/select/*"), QStringLiteral("property/select/a/b")));

    QVERIFY(!RobotMessageBus::topicMatches(QStringLiteral("property/select/*"), QStringLiteral("property/commit/armBasic")));

    // 模式段多于 topic 段时不算命中。

    QVERIFY(!RobotMessageBus::topicMatches(QStringLiteral("property/select/*"), QStringLiteral("property/select")));

}



void TestMessageBus::unsubscribeStopsDelivery()

{

    RobotMessageBus bus;

    int count = 0;

    const RobotMessageBus::SubscriptionId id = bus.subscribe(

        RobotMessageTopics::propertySelectAny(),

        [&count](const RobotMessageEnvelope&) { ++count; });

    QCOMPARE(bus.subscriptionCount(), 1);



    const QString topic = RobotMessageTopics::propertySelect(RobotPropertyPageIds::Empty);

    const RobotPropertyPayload payload = RobotPropertyPayload::make(RobotPropertyPageIds::Empty, QString());

    bus.publish(topic, QStringLiteral("test"), payload);

    QCOMPARE(count, 1);



    bus.unsubscribe(id);

    QCOMPARE(bus.subscriptionCount(), 0);

    bus.publish(topic, QStringLiteral("test"), payload);

    QCOMPARE(count, 1);

}



void TestMessageBus::crossThreadDeliveryReachesSubscriberThread()

{

    RobotMessageBus bus;

    const QString topic = RobotMessageTopics::propertyCommit(RobotPropertyPageIds::FloorGrid);



    // 订阅者住在 worker 线程，因此发布方线程不能直调它的回调。

    QThread worker;

    worker.start();



    auto* context = new QObject;

    context->moveToThread(&worker);



    std::atomic<int> received{0};

    RobotMessageBus::SubscriptionId id = 0;

    // 订阅必须在订阅者线程里发起：总线以订阅时所在线程作为回调线程。

    QMetaObject::invokeMethod(

        context,

        [&]() {

            id = bus.subscribe(topic, [&received](const RobotMessageEnvelope&) {

                received.fetch_add(1, std::memory_order_relaxed);

            });

        },

        Qt::BlockingQueuedConnection);

    QVERIFY(id != 0);



    constexpr int kCount = 500;

    for (int index = 0; index < kCount; ++index)

    {

        bus.publish(topic, QStringLiteral("test"), floorGridPayload(index));

    }



    // 投递是异步的，publish 返回时跨线程订阅者尚未处理完。

    QTRY_COMPARE(received.load(std::memory_order_relaxed), kCount);



    // context 属于 worker 线程，必须在那边销毁，不能让主线程的栈退出时顺手删掉。

    context->deleteLater();



    worker.quit();

    QVERIFY(worker.wait(3000));



    // 线程退出后总线必须把它的收件箱与订阅一起丢掉：留下来只会让后续 publish 往

    // 一个没人消费的队列里堆积。

    QCOMPARE(bus.subscriptionCount(), 0);

    QCOMPARE(bus.pendingCrossThreadCount(), 0);



    // 订阅已随线程回收，此时再发不应有任何投递，也不应崩。

    bus.publish(topic, QStringLiteral("test"), floorGridPayload(1.0));

    QCOMPARE(received.load(std::memory_order_relaxed), kCount);

}



void TestMessageBus::newerSchemaVersionIsRejected()

{

    QJsonObject json;

    json.insert(QStringLiteral("topic"), QStringLiteral("property/commit/floorGrid"));

    json.insert(QStringLiteral("schemaVersion"), static_cast<int>(kRobotMessageSchemaVersion) + 1);

    json.insert(QStringLiteral("payloadType"), QStringLiteral("RobotWorldFloorGridParams"));

    json.insert(QStringLiteral("payload"), QJsonObject());



    RobotMessageEnvelope envelope;

    QString errorMessage;

    QVERIFY(!robotMessageEnvelopeFromJson(json, envelope, &errorMessage));

    QVERIFY(errorMessage.contains(QStringLiteral("schemaVersion")));

}



void TestMessageBridge::initTestCase()

{

    registerFloorGridCodec();

}



void TestMessageBridge::bridgeForwardsAcrossTransport()

{

    RobotMessageLoopbackTransport left(QStringLiteral("left"));

    RobotMessageLoopbackTransport right(QStringLiteral("right"));

    left.setPeer(&right);

    right.setPeer(&left);



    RobotMessageBus leftBus;

    RobotMessageBus rightBus;

    RobotMessageBridge leftBridge;

    RobotMessageBridge rightBridge;

    QString errorMessage;

    QVERIFY2(leftBridge.attach(&leftBus, &left, &errorMessage), qPrintable(errorMessage));

    QVERIFY2(rightBridge.attach(&rightBus, &right, &errorMessage), qPrintable(errorMessage));



    const QString topic = RobotMessageTopics::propertyCommit(RobotPropertyPageIds::FloorGrid);

    QVector<double> seen;

    rightBus.subscribeTyped<RobotWorldFloorGridParams>(

        topic,

        [&seen](const RobotWorldFloorGridParams& params) { seen.append(params.cellSizeMm); });



    leftBus.publish(topic, QStringLiteral("modelViewer"), floorGridPayload(750.0));



    QCOMPARE(seen.size(), 1);

    QCOMPARE(seen.at(0), 750.0);

    QCOMPARE(leftBridge.sentCount(), quint64(1));

    QCOMPARE(rightBridge.receivedCount(), quint64(1));

}



void TestMessageBridge::bridgeDoesNotEchoRemoteMessages()

{

    RobotMessageLoopbackTransport left(QStringLiteral("left"));

    RobotMessageLoopbackTransport right(QStringLiteral("right"));

    left.setPeer(&right);

    right.setPeer(&left);



    RobotMessageBus leftBus;

    RobotMessageBus rightBus;

    RobotMessageBridge leftBridge;

    RobotMessageBridge rightBridge;

    QVERIFY(leftBridge.attach(&leftBus, &left));

    QVERIFY(rightBridge.attach(&rightBus, &right));



    const QString topic = RobotMessageTopics::propertyCommit(RobotPropertyPageIds::FloorGrid);

    leftBus.publish(topic, QStringLiteral("modelViewer"), floorGridPayload(120.0));



    // 右侧收到后不得再送回左侧，否则两端互相转发同一条消息形成风暴。

    QCOMPARE(rightBridge.receivedCount(), quint64(1));

    QCOMPARE(rightBridge.sentCount(), quint64(0));

    QCOMPARE(leftBridge.receivedCount(), quint64(0));

}



void TestMessageBridge::bridgeForwardsOverNngIpc()

{

    // 真链路自检：走一遍 nng 的 listen/dial/pub/sub，确认信封能跨套接字往返。

    // 地址带上 pid，避免并行跑测试时抢同一个命名管道。

    const QString address =

        QStringLiteral("ipc://robot-bus-test-%1").arg(QCoreApplication::applicationPid());



    RobotNngMessageTransport publisher(QStringLiteral("pub"));

    publisher.setPublishAddress(address);

    RobotNngMessageTransport subscriber(QStringLiteral("sub"));

    subscriber.setSubscribeAddresses({address});



    RobotMessageBus publishBus;

    RobotMessageBus subscribeBus;

    RobotMessageBridge publishBridge;

    RobotMessageBridge subscribeBridge;

    QString errorMessage;

    QVERIFY2(publishBridge.attach(&publishBus, &publisher, &errorMessage), qPrintable(errorMessage));

    QVERIFY2(subscribeBridge.attach(&subscribeBus, &subscriber, &errorMessage), qPrintable(errorMessage));



    const QString topic = RobotMessageTopics::propertyCommit(RobotPropertyPageIds::FloorGrid);

    std::atomic<int> seen{0};

    subscribeBus.subscribeTyped<RobotWorldFloorGridParams>(

        topic,

        [&seen](const RobotWorldFloorGridParams&) { seen.fetch_add(1, std::memory_order_relaxed); });



    // pub/sub 会丢掉订阅方连上之前发出的消息，因此反复发直到收到为止。

    QElapsedTimer timer;

    timer.start();

    while (seen.load(std::memory_order_relaxed) == 0 && timer.elapsed() < 10000)

    {

        publishBus.publish(topic, QStringLiteral("modelViewer"), floorGridPayload(333.0));

        QCoreApplication::processEvents(QEventLoop::AllEvents, 50);

        QThread::msleep(20);

    }

    QVERIFY2(seen.load(std::memory_order_relaxed) > 0, "nng 链路未收到任何信封");

    QVERIFY(publishBridge.sentCount() > 0);



    publisher.close();

    subscriber.close();

}



void TestUndoManager::undoPropertyCommitCoalesce()

{

    registerFloorGridCodec();

    RobotMessageBus bus;

    RobotUndoManager undoManager;

    int publishCount = 0;

    bus.subscribe(

        RobotMessageTopics::propertyCommitAny(),

        [&publishCount](const RobotMessageEnvelope&) { ++publishCount; });



    const RobotPropertyPayload baseline = floorGridPayload(1000.0);

    const RobotPropertyPayload edit1 = floorGridPayload(1100.0);

    const RobotPropertyPayload edit2 = floorGridPayload(1200.0);

    const QString mergeKey = QStringLiteral("floorGrid|singleton");



    undoManager.recordAndPublish(

        &bus,

        RobotUndoCommandIds::PropertyCommitPrefix + RobotPropertyPageIds::FloorGrid,

        RobotMessageTopics::propertyCommit(RobotPropertyPageIds::FloorGrid),

        QStringLiteral("test"),

        baseline,

        edit1,

        mergeKey,

        QStringLiteral("edit1"));

    undoManager.recordAndPublish(

        &bus,

        RobotUndoCommandIds::PropertyCommitPrefix + RobotPropertyPageIds::FloorGrid,

        RobotMessageTopics::propertyCommit(RobotPropertyPageIds::FloorGrid),

        QStringLiteral("test"),

        baseline,

        edit2,

        mergeKey,

        QStringLiteral("edit2"));



    QVERIFY(undoManager.canUndo());

    QVERIFY(!undoManager.canRedo());

    QCOMPARE(publishCount, 2);



    undoManager.undo(&bus);

    QVERIFY(!undoManager.canUndo());

    QVERIFY(undoManager.canRedo());

    QCOMPARE(publishCount, 3);

}



void TestUndoManager::undoRedoRoundTrip()

{

    registerFloorGridCodec();

    RobotMessageBus bus;

    RobotUndoManager undoManager;

    RobotWorldFloorGridParams lastParams;

    bus.subscribeTyped<RobotWorldFloorGridParams>(

        RobotMessageTopics::propertyCommit(RobotPropertyPageIds::FloorGrid),

        [&lastParams](const RobotWorldFloorGridParams& params) { lastParams = params; });



    const RobotPropertyPayload before = floorGridPayload(500.0);

    const RobotPropertyPayload after = floorGridPayload(750.0);

    undoManager.pushAndPublish(

        &bus,

        RobotUndoCommandIds::PropertyCommitPrefix + RobotPropertyPageIds::FloorGrid,

        RobotMessageTopics::propertyCommit(RobotPropertyPageIds::FloorGrid),

        QStringLiteral("test"),

        before,

        after,

        QStringLiteral("floorGrid|singleton"),

        QStringLiteral("grid"));



    QCOMPARE(lastParams.cellSizeMm, 750.0);

    undoManager.undo(&bus);

    QCOMPARE(lastParams.cellSizeMm, 500.0);

    undoManager.redo(&bus);

    QCOMPARE(lastParams.cellSizeMm, 750.0);

}



void TestUndoManager::undoSkipsReentrantPush()

{

    registerFloorGridCodec();

    RobotMessageBus bus;

    RobotUndoManager undoManager;

    const RobotPropertyPayload payload = floorGridPayload(100.0);



    undoManager.pushAndPublish(

        &bus,

        RobotUndoCommandIds::PropertyCommitPrefix + RobotPropertyPageIds::FloorGrid,

        RobotMessageTopics::propertyCommit(RobotPropertyPageIds::FloorGrid),

        QStringLiteral("test"),

        floorGridPayload(50.0),

        payload,

        QStringLiteral("once"),

        QStringLiteral("once"));

    QVERIFY(undoManager.canUndo());



    undoManager.recordAndPublish(

        &bus,

        RobotUndoCommandIds::PropertyCommitPrefix + RobotPropertyPageIds::FloorGrid,

        RobotMessageTopics::propertyCommit(RobotPropertyPageIds::FloorGrid),

        robotUndoSourceId(),

        floorGridPayload(10.0),

        floorGridPayload(20.0),

        QStringLiteral("ignored"),

        QStringLiteral("ignored"));

    undoManager.recordAndPublish(

        &bus,

        RobotUndoCommandIds::PropertyCommitPrefix + RobotPropertyPageIds::FloorGrid,

        RobotMessageTopics::propertyCommit(RobotPropertyPageIds::FloorGrid),

        robotRedoSourceId(),

        floorGridPayload(30.0),

        floorGridPayload(40.0),

        QStringLiteral("ignored2"),

        QStringLiteral("ignored2"));



    undoManager.undo(&bus);

    QVERIFY(undoManager.canRedo());

}



void TestUndoManager::undoStackMaxDepth()

{

    registerFloorGridCodec();

    RobotMessageBus bus;

    RobotUndoManager undoManager;



    for (int i = 0; i < RobotUndoLimits::MaxUndoSteps + 1; ++i)

    {

        undoManager.pushRecord(

            RobotUndoCommandIds::PropertyCommitPrefix + RobotPropertyPageIds::FloorGrid,

            RobotMessageTopics::propertyCommit(RobotPropertyPageIds::FloorGrid),

            floorGridPayload(100.0 + i),

            floorGridPayload(200.0 + i),

            QString(),

            QStringLiteral("step-%1").arg(i));

    }



    QCOMPARE(undoManager.undoDepth(), RobotUndoLimits::MaxUndoSteps);

    QCOMPARE(undoManager.undoDescription(), QStringLiteral("step-5"));



    for (int i = 0; i < RobotUndoLimits::MaxUndoSteps; ++i)

    {

        QVERIFY(undoManager.canUndo());

        undoManager.undo(&bus);

    }

    QVERIFY(!undoManager.canUndo());

}



void TestMessageHandlerRegistry::dispatchInvokesBoundHandler()

{

    RobotMessageHandlerRegistry registry;

    RobotServiceContext context;

    int callCount = 0;

    registry.bind(

        RobotMessageTopics::propertyCommit(RobotPropertyPageIds::FloorGrid),

        QStringLiteral("test.floorGrid"),

        [&callCount](const RobotMessageEnvelope&, RobotServiceContext&) { ++callCount; });



    RobotMessageEnvelope envelope;

    envelope.topic = RobotMessageTopics::propertyCommit(RobotPropertyPageIds::FloorGrid);

    registry.dispatch(envelope, context);

    QCOMPARE(callCount, 1);

}



void TestMessageHandlerRegistry::handlerIdsForTopic()

{

    RobotMessageHandlerRegistry registry;

    registry.bind(

        RobotMessageTopics::propertyCommitAny(),

        QStringLiteral("test.anyCommit"),

        [](const RobotMessageEnvelope&, RobotServiceContext&) {});

    const QStringList ids = registry.handlerIdsForTopic(

        RobotMessageTopics::propertyCommit(RobotPropertyPageIds::FloorGrid));

    QVERIFY(ids.contains(QStringLiteral("test.anyCommit")));

}



void TestProgramServiceCommit::logicInstructionMutation()

{

    RobotRobotProgram program;

    RobotMotionInstruction instruction;

    instruction.type = RobotMotionInstructionType::Wait;

    instruction.name = QStringLiteral("wait1");

    program.addInstruction(instruction);



    RobotMotionInstruction edited = instruction;

    edited.name = QStringLiteral("wait2");

    QVERIFY(RobotProgramMutation::applyLogicInstructionEdit(program, 0, edited));

    QCOMPARE(program.instructions()[0].name, QStringLiteral("wait2"));

}



void TestProgramServiceCommit::registryRoundTrip()

{

    registerLogicInstructionCodecs();

    RobotMessageBus bus;

    RobotApplicationState applicationState;

    RobotProgramService programService;

    RobotArmService armService;

    RobotMessageHandlerRegistry registry;

    RobotServiceContext context;

    context.setBus(&bus);

    context.setApplicationState(&applicationState);

    context.setProgramService(&programService);

    context.setArmService(&armService);



    const QString armId = QStringLiteral("arm-test");

    applicationState.ensureArmData(armId);

    RobotMotionInstruction instruction;

    instruction.type = RobotMotionInstructionType::On;

    instruction.name = QStringLiteral("signalA");

    applicationState.programSetRef(armId).activeProgram().addInstruction(instruction);

    armService.setApplicationState(&applicationState);

    armService.setActiveArmIdProvider([armId]() { return armId; });

    programService.setApplicationState(&applicationState);



    robotRegisterApplicationHandlers(registry, context);



    RobotLogicInstructionData data;

    data.index = 0;

    data.instruction = instruction;

    data.instruction.name = QStringLiteral("signalB");



    int updatedCount = 0;

    bus.subscribeTyped<RobotProgramInstructionUpdatedEvent>(

        RobotMessageTopics::ProgramInstructionUpdated(),

        [&updatedCount](const RobotProgramInstructionUpdatedEvent&) { ++updatedCount; });



    RobotMessageEnvelope envelope;

    envelope.topic = RobotMessageTopics::propertyCommit(RobotPropertyPageIds::LogicInstruction);

    envelope.payload = RobotPropertyPayload::make(RobotPropertyPageIds::LogicInstruction, data);

    registry.dispatch(envelope, context);



    QCOMPARE(

        applicationState.programSetRef(armId).activeProgram().instructions()[0].name,

        QStringLiteral("signalB"));

    QCOMPARE(updatedCount, 1);

}



void TestSceneServiceFloorGrid::registryPublishesUpdated()

{

    registerFloorGridCodec();

    qRegisterMetaType<RobotSceneFloorGridUpdatedEvent>("RobotSceneFloorGridUpdatedEvent");



    RobotMessageBus bus;

    RobotSceneService sceneService;

    RobotMessageHandlerRegistry registry;

    RobotServiceContext context;

    context.setBus(&bus);

    context.setSceneService(&sceneService);

    robotRegisterApplicationHandlers(registry, context);



    int updatedCount = 0;

    bus.subscribeTyped<RobotSceneFloorGridUpdatedEvent>(

        RobotMessageTopics::SceneFloorGridUpdated(),

        [&updatedCount](const RobotSceneFloorGridUpdatedEvent& event) {

            ++updatedCount;

            QCOMPARE(event.params.cellSizeMm, 800.0);

        });



    RobotWorldFloorGridParams params;

    params.cellSizeMm = 800.0;

    RobotMessageEnvelope envelope;

    envelope.topic = RobotMessageTopics::propertyCommit(RobotPropertyPageIds::FloorGrid);

    envelope.payload = RobotPropertyPayload::make(RobotPropertyPageIds::FloorGrid, params);

    registry.dispatch(envelope, context);

    QCOMPARE(updatedCount, 1);

}



void TestWaypointServiceCrud::addedPublishesUpdated()

{

    qRegisterMetaType<RobotPoseWaypointData>("RobotPoseWaypointData");



    RobotMessageBus bus;

    RobotWaypointService waypointService;

    RobotMessageHandlerRegistry registry;

    RobotServiceContext context;

    context.setBus(&bus);

    context.setWaypointService(&waypointService);

    robotRegisterApplicationHandlers(registry, context);



    int updatedCount = 0;

    bus.subscribe(

        RobotMessageTopics::ScenePoseWaypointUpdated(),

        [&updatedCount](const RobotMessageEnvelope& envelope) {

            ++updatedCount;

            RobotPoseWaypointData data;

            QVERIFY(envelope.payload.tryGet(data));

            QCOMPARE(data.id, QStringLiteral("wp-1"));

        });



    RobotPoseWaypointData data;

    data.id = QStringLiteral("wp-1");

    data.name = QStringLiteral("P1");

    RobotMessageEnvelope envelope;

    envelope.topic = RobotMessageTopics::PoseWaypointAdded();

    envelope.payload = RobotPropertyPayload::make(RobotPropertyPageIds::PoseWaypoint, data);

    registry.dispatch(envelope, context);

    QCOMPARE(updatedCount, 1);

}



void TestArmServiceImportRemove::jointEditHandlerRegistered()

{

    RobotMessageHandlerRegistry registry;

    RobotServiceContext context;

    robotRegisterApplicationHandlers(registry, context);



    const QStringList ids = registry.handlerIdsForTopic(

        RobotMessageTopics::armTopic(QStringLiteral("arm-a"), RobotMessageTopics::ArmJointsEdited()));

    QVERIFY(ids.contains(QStringLiteral("ArmService.commitJointState")));

}



void TestTpStrategyCommand::previewPathPublishesResult()

{

    qRegisterMetaType<RobotCommandTpPreviewPathRequest>("RobotCommandTpPreviewPathRequest");

    qRegisterMetaType<RobotCommandTpPreviewPathResult>("RobotCommandTpPreviewPathResult");



    RobotMessageBus bus;

    RobotTpStrategyService tpStrategyService;

    RobotMessageHandlerRegistry registry;

    RobotServiceContext context;

    context.setBus(&bus);

    context.setTpStrategyService(&tpStrategyService);

    robotRegisterApplicationHandlers(registry, context);



    int resultCount = 0;

    bus.subscribeTyped<RobotCommandTpPreviewPathResult>(

        RobotMessageTopics::CommandTpPreviewPathResult(),

        [&resultCount](const RobotCommandTpPreviewPathResult& result) {

            ++resultCount;

            QCOMPARE(result.posesMm.size(), size_t(1));

        });



    RobotCommandTpPreviewPathRequest request;

    request.posesMm.push_back(Pose6d{});

    request.posesMm.back().x = 1.0;

    RobotMessageEnvelope envelope;

    envelope.topic = RobotMessageTopics::CommandTpPreviewPathRequest();

    envelope.payload = RobotPropertyPayload::make(QStringLiteral("tpPreviewPath"), request);

    registry.dispatch(envelope, context);

    QCOMPARE(resultCount, 1);

}



int main(int argc, char* argv[])

{

    QApplication app(argc, argv);



    int status = 0;

    TestPropertyPageRegistry registryTests;

    status |= QTest::qExec(&registryTests, argc, argv);

    TestPropertiesPanel panelTests;

    status |= QTest::qExec(&panelTests, argc, argv);

    TestMessageBus busTests;

    status |= QTest::qExec(&busTests, argc, argv);

    TestMessageBridge bridgeTests;

    status |= QTest::qExec(&bridgeTests, argc, argv);

    TestUndoManager undoTests;

    status |= QTest::qExec(&undoTests, argc, argv);

    TestMessageHandlerRegistry registryTests2;

    status |= QTest::qExec(&registryTests2, argc, argv);

    TestProgramServiceCommit programServiceTests;

    status |= QTest::qExec(&programServiceTests, argc, argv);

    TestSceneServiceFloorGrid sceneServiceTests;

    status |= QTest::qExec(&sceneServiceTests, argc, argv);

    TestWaypointServiceCrud waypointServiceTests;

    status |= QTest::qExec(&waypointServiceTests, argc, argv);

    TestArmServiceImportRemove armServiceTests;

    status |= QTest::qExec(&armServiceTests, argc, argv);

    TestTpStrategyCommand tpStrategyTests;

    status |= QTest::qExec(&tpStrategyTests, argc, argv);

    return status;

}

