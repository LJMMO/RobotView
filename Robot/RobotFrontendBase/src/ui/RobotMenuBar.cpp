#include "ui/RobotMenuBar.h"

#include "io/RobotAppLogger.h"

#include <QAction>
#include <QDockWidget>
#include <QMainWindow>
#include <QMenuBar>
#include <QStackedWidget>

RobotMenuBar::RobotMenuBar(QMainWindow* window, QObject* parent)
    : QObject(parent)
    , window_(window)
{
}

void RobotMenuBar::createPage(
    const QString& title,
    const QStringList& visibleDockTitles,
    int centralPageIndex)
{
    PageConfig config;
    config.title = title;
    config.visibleDockTitles = visibleDockTitles;
    config.centralPageIndex = centralPageIndex;
    pages_.push_back(config);
}

void RobotMenuBar::setCentralStack(QStackedWidget* stack)
{
    centralStack_ = stack;
}

void RobotMenuBar::setDockWindow(QMainWindow* window)
{
    dockWindow_ = window;
}

void RobotMenuBar::installOn(QMenuBar* menuBar, bool showPageSwitcher)
{
    if (!menuBar || pages_.isEmpty())
    {
        return;
    }

    menuBar_ = menuBar;
    pageActions_.clear();

    if (showPageSwitcher)
    {
        for (int index = 0; index < pages_.size(); ++index)
        {
            const PageConfig& config = pages_[index];
            QAction* action = menuBar_->addAction(config.title);
            pageActions_.push_back(action);

            connect(action, &QAction::triggered, this, [this, index]() {
                applyPage(index);
            });
        }
    }

    switchToPage(0);
}

void RobotMenuBar::switchToPage(int pageIndex)
{
    applyPage(pageIndex);
}

int RobotMenuBar::currentPageIndex() const
{
    return currentPageIndex_;
}

void RobotMenuBar::applyPage(int pageIndex)
{
    if (!window_ || pageIndex < 0 || pageIndex >= pages_.size())
    {
        return;
    }

    const int previousIndex = currentPageIndex_;
    const bool didSwitchPage = previousIndex != pageIndex;
    currentPageIndex_ = pageIndex;
    const PageConfig& page = pages_[pageIndex];

    if (didSwitchPage)
    {
        RobotAppLogger::instance().clearPanel();
    }

    // 固定挂载框始终显示；其余面板保持当前可见性（由右键菜单控制）。
    const QMainWindow* host = dockWindow_ ? dockWindow_ : window_;
    const QList<QDockWidget*> dockWidgets =
        host ? host->findChildren<QDockWidget*>() : QList<QDockWidget*>();
    for (QDockWidget* dockWidget : dockWidgets)
    {
        if (!dockWidget)
        {
            continue;
        }
        if (dockWidget->objectName() == QStringLiteral("LogDock"))
        {
            continue;
        }
        if (page.visibleDockTitles.contains(dockWidget->windowTitle()))
        {
            dockWidget->setVisible(true);
        }
    }

    if (centralStack_)
    {
        centralStack_->setCurrentIndex(page.centralPageIndex);
    }

    if (QMenuBar* bar = window_->menuBar())
    {
        bar->raise();
        bar->setEnabled(true);
    }

    if (didSwitchPage)
    {
        const QString workspaceName = tr("三维预览与手眼标定");

        RV_LOG_INFO(tr("======== 页面切换 ========"));
        RV_LOG_INFO(tr("当前页面: %1").arg(page.title));
        RV_LOG_INFO(tr("工作区: %1").arg(workspaceName));
        RV_LOG_INFO(tr("可见面板: %1").arg(page.visibleDockTitles.join(QStringLiteral("、"))));
        emit pageChanged(pageIndex);
    }

    emit pageActivated(pageIndex);
}

void RobotMenuBar::camWidgetCommunicate(const QString& message)
{
    if (message == QStringLiteral("SwitchCalibrationPage"))
    {
        switchToPage(0);
    }
    else if (message == QStringLiteral("SwitchViewportPage"))
    {
        switchToPage(1);
    }
}
