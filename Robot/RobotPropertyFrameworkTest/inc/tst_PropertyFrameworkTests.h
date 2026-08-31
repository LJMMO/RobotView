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

class TestPropertyRouter : public QObject
{
    Q_OBJECT

private slots:
    void dispatchCommittedInvokesHandler();
};

class TestSelectionBroker : public QObject
{
    Q_OBJECT

private slots:
    void publishEmitsSelectionRequested();
};

#endif
