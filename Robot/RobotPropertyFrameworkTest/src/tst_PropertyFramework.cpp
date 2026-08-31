#include "tst_PropertyFrameworkTests.h"

#include "ui/RobotPropertyPageIds.h"
#include "ui/RobotPropertyPagesInit.h"
#include "ui/RobotPropertyPayload.h"
#include "ui/RobotSelectionBroker.h"
#include "ui/properties/RobotEmptyPropertyPage.h"
#include "ui/properties/RobotPropertyPage.h"
#include "ui/properties/RobotPropertyPageRegistry.h"
#include "ui/RobotOsgModelPropertiesPanel.h"
#include "app/RobotPropertyRouter.h"

#include "model/RobotWorldFloorGrid.h"

#include <QApplication>
#include <QSignalSpy>
#include <QStackedWidget>
#include <QtTest>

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

void TestPropertyRouter::dispatchCommittedInvokesHandler()
{
    RobotPropertyRouter router;
    bool handled = false;
    router.bind<RobotWorldFloorGridParams>(
        RobotPropertyPageIds::FloorGrid,
        [&handled](const RobotWorldFloorGridParams& params) {
            handled = true;
            QCOMPARE(params.cellSizeMm, 1000.0);
        });

    RobotWorldFloorGridParams params;
    params.cellSizeMm = 1000.0;
    router.dispatchCommitted(RobotPropertyPayload::make(RobotPropertyPageIds::FloorGrid, params));
    QVERIFY(handled);
}

void TestSelectionBroker::publishEmitsSelectionRequested()
{
    robotInitPropertyPanel();
    RobotSelectionBroker broker;
    QSignalSpy spy(&broker, &RobotSelectionBroker::selectionRequested);

    RobotPropertySelection selection;
    selection.sourceModuleId = QStringLiteral("deviceLibrary");
    selection.payload = RobotPropertyPayload::make(RobotPropertyPageIds::Empty, QString());
    broker.publish(selection);

    QCOMPARE(spy.count(), 1);
    const auto args = spy.takeFirst();
    const auto published = qvariant_cast<RobotPropertySelection>(args.at(0));
    QCOMPARE(published.sourceModuleId, QStringLiteral("deviceLibrary"));
    QCOMPARE(published.payload.pageId(), RobotPropertyPageIds::Empty);
}

int main(int argc, char* argv[])
{
    QApplication app(argc, argv);

    int status = 0;
    TestPropertyPageRegistry registryTests;
    status |= QTest::qExec(&registryTests, argc, argv);
    TestPropertiesPanel panelTests;
    status |= QTest::qExec(&panelTests, argc, argv);
    TestPropertyRouter routerTests;
    status |= QTest::qExec(&routerTests, argc, argv);
    TestSelectionBroker brokerTests;
    status |= QTest::qExec(&brokerTests, argc, argv);
    return status;
}
