#ifndef _ROBOTVIEW_ROBOT_VIEW_H_
#define _ROBOTVIEW_ROBOT_VIEW_H_

#include <QtWidgets/QMainWindow>

#include "ui_RobotView.h"
#include "ui/RobotAppTheme.h"

#include <QList>
#include <QString>

class QAction;
class QCloseEvent;
class QDockWidget;
class QTabWidget;
class RobotDocument;
class RobotMenuBar;
class RobotLogPanelWidget;

// 应用外壳：管理多个独立工作区文档、全局菜单与运行信息面板。
class RobotView : public QMainWindow
{
    Q_OBJECT

public:
    RobotView(QWidget* parent = nullptr);
    ~RobotView() override;

protected:
    void closeEvent(QCloseEvent* event) override;

private:
    RobotDocument* createDocument();
    RobotDocument* currentDocument() const;
    void setCurrentDocument(RobotDocument* document);
    bool closeDocument(RobotDocument* document);
    bool promptSaveDocumentIfNeeded(RobotDocument* document);
    bool saveDocument(RobotDocument* document, const QString& filePath);
    void refreshDocumentTabTitle(RobotDocument* document);
    void createInitialDocument();
    void activateDocumentAt(int index);
    void onDocumentTabChanged(int index);
    void onThemeSelected(RobotAppTheme::ThemeId theme);
    void onOpenSettings();
    void onPageActivated(int index);
    void applyThemeToAll();
    void onNewProject();
    void onOpenProject();
    void onSaveProject();
    void onSaveProjectAs();
    void onCloseProject();
    void onImportPointCloud();
    void onImportCadModel();
    void onExportPointCloud();
    void updateWindowTitleForProject();
    void bindDocumentSignals(RobotDocument* document);
    void attachLogPanelToDocument(RobotDocument* document);
    void setupEditMenu();
    void updateUndoActionsForCurrentDocument();

    Ui::RobotViewClass ui;

    RobotLogPanelWidget* logPanel_ = nullptr;
    RobotMenuBar* pageMenuBar_ = nullptr;
    QTabWidget* documentTabs_ = nullptr;
    QAction* undoAction_ = nullptr;
    QAction* redoAction_ = nullptr;
    QList<RobotDocument*> documents_;
};

#endif // _ROBOTVIEW_ROBOT_VIEW_H_
