#ifndef _ROBOTVIEW_ROBOT_MENU_BAR_H_
#define _ROBOTVIEW_ROBOT_MENU_BAR_H_
#include "RobotExport.h"

#include <QList>
#include <QObject>
#include <QString>
#include <QStringList>

class QAction;
class QMainWindow;
class QMenuBar;
class QStackedWidget;

class ROBOTFRONTENDBASE_API RobotMenuBar : public QObject
{
    Q_OBJECT

public:
    struct PageConfig
    {
        QString title;
        QStringList visibleDockTitles;
        int centralPageIndex = 0;
    };

    explicit RobotMenuBar(QMainWindow* window, QObject* parent = nullptr);

    void createPage(
        const QString& title,
        const QStringList& visibleDockTitles,
        int centralPageIndex = 0);

    void setCentralStack(QStackedWidget* stack);
    void setDockWindow(QMainWindow* window);
    // showPageSwitcher=false：不在菜单栏添加页面切换项（界面固定三维工作区时使用）。
    void installOn(QMenuBar* menuBar, bool showPageSwitcher = true);

    void switchToPage(int pageIndex);
    int currentPageIndex() const;

public slots:
    void camWidgetCommunicate(const QString& message);

signals:
    void pageChanged(int pageIndex);
    void pageActivated(int pageIndex);

private:
    void applyPage(int pageIndex);
    void logPageSwitch(const PageConfig& page);
    static QString centralAreaName(int centralPageIndex);

    QMainWindow* window_ = nullptr;
    QMainWindow* dockWindow_ = nullptr;
    QStackedWidget* centralStack_ = nullptr;
    QMenuBar* menuBar_ = nullptr;
    QList<QAction*> pageActions_;
    QList<PageConfig> pages_;
    int currentPageIndex_ = 0;
};

#endif // _ROBOTVIEW_ROBOT_MENU_BAR_H_
