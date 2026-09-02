#ifndef _ROBOT_PROPERTY_FRAMEWORK_TESTS_H_
#define _ROBOT_PROPERTY_FRAMEWORK_TESTS_H_

#include <QObject>

class TestPropertyPageRegistry : public QObject
{
    Q_OBJECT

private slots:
    void duplicateRegistrationRejected();
    void unknownPageReturnsNull();
    void emptyPageRegisteredAfterInit();
};

class TestPropertiesPanel : public QObject
{
    Q_OBJECT

private slots:
    void showSelectionLoadsRegisteredPage();
};

class TestMessageBus : public QObject
{
    Q_OBJECT

private slots:
    void typedSubscribeInvokesHandler();
    void typedSubscribeIgnoresMismatchedPayload();
    void publishFillsEnvelopeMetadata();
    void topicWildcardMatching();
    void unsubscribeStopsDelivery();
    void crossThreadDeliveryReachesSubscriberThread();
    void newerSchemaVersionIsRejected();
};
{
    Q_OBJECT

private slots:
    void initTestCase();
    void bridgeForwardsAcrossTransport();
    void bridgeDoesNotEchoRemoteMessages();
    void bridgeForwardsOverNngIpc();
};

class TestUndoManager : public QObject
{
    Q_OBJECT

private slots:
    void undoPropertyCommitCoalesce();
    void undoRedoRoundTrip();
    void undoSkipsReentrantPush();
    void undoStackMaxDepth();
};

class TestMessageHandlerRegistry : public QObject
{
    Q_OBJECT

private slots:
    void dispatchInvokesBoundHandler();
    void handlerIdsForTopic();
};

class TestProgramServiceCommit : public QObject
{
    Q_OBJECT

private slots:
    void logicInstructionMutation();
    void registryRoundTrip();
};

class TestSceneServiceFloorGrid : public QObject
{
    Q_OBJECT

private slots:
    void registryPublishesUpdated();
};

class TestWaypointServiceCrud : public QObject
{
    Q_OBJECT

private slots:
    void addedPublishesUpdated();
};

class TestArmServiceImportRemove : public QObject
{
    Q_OBJECT

private slots:
    void jointEditHandlerRegistered();
};

class TestTpStrategyCommand : public QObject
{
    Q_OBJECT

private slots:
    void previewPathPublishesResult();
};

#endif
