#ifndef _ROBOTVIEW_DOCUMENT_H_
#define _ROBOTVIEW_DOCUMENT_H_

#include "app/RobotJunDocument.h"

#include "ui/RobotPropertyPayload.h"

#include <QObject>
#include <QString>
#include <QVector>

class QDockWidget;
class QMainWindow;
class QTabBar;
class QWidget;
class RobotDataManager;
class RobotHandEyeModule;
class RobotModelViewerModule;
class RobotDeviceLibraryModule;
class RobotPointCloudProcessingModule;
class RobotTpStrategyModule;
class RobotPropertyRouter;
class RobotSelectionBroker;
class RobotProgramExportModule;

// 一个独立工作区文档：拥有自己的数据管理器、功能模块、dock 布局与 .jun 工程状态。
class RobotDocument : public QObject
{
    Q_OBJECT

public:
    explicit RobotDocument(QObject* parent = nullptr);
    ~RobotDocument() override;

    QMainWindow* window() const { return window_; }
    QWidget* containerWidget() const { return containerWidget_; }
    RobotJunDocument& junDocument() { return junDocument_; }
    const RobotJunDocument& junDocument() const { return junDocument_; }

    RobotDataManager* dataManager() const { return dataManager_; }
    RobotHandEyeModule* handEyeModule() const { return handEyeModule_; }
    RobotModelViewerModule* modelViewerModule() const { return modelViewerModule_; }
    RobotDeviceLibraryModule* deviceLibraryModule() const { return deviceLibraryModule_; }
    RobotPointCloudProcessingModule* pointCloudProcessingModule() const
    {
        return pointCloudProcessingModule_;
    }
    RobotTpStrategyModule* tpStrategyModule() const { return tpStrategyModule_; }
    RobotProgramExportModule* programExportModule() const { return programExportModule_; }

    QString displayName() const { return displayName_; }
    void setDisplayName(const QString& name);

    bool isDirty() const { return dirty_; }
    void setDirty(bool dirty);

    void initialize();
    void activate();
    void deactivate();
    void applyTheme();
    void applyAppSettings();
    void saveSettings();

    /// 将进程级共享「运行信息」面板挂到本文档中间视口下方。
    void attachSharedLogPanel(QWidget* panel);
    void detachSharedLogPanel();
    QDockWidget* logDock() const { return logDock_; }

signals:
    void displayNameChanged(const QString& name);
    void dirtyChanged(bool dirty);

private:
    struct ModuleDock
    {
        QDockWidget* dock = nullptr;
        int preferredWidth = 320;
        Qt::DockWidgetArea area = Qt::LeftDockWidgetArea;
        QString tabGroup;
    };

    void setupModules();
    void buildModuleDocks();
    void connectPropertyRouter();
    void connectSelectionBroker();
    void publishPropertySelection(const QString& sourceModuleId, const RobotPropertyPayload& payload);
    void connectModules();
    void connectViewerLeftDockTabs();
    void registerFrontendObjects();
    void applyViewerLeftDockDefaults();
    QVector<QDockWidget*> viewerLeftDocks() const;
    QTabBar* findViewerLeftTabBar() const;
    void onViewerLeftDockTabChanged(QTabBar* tabBar, int index);
    void onDockVisibilityToggleRequested(const QString& objectId);
    void updateLeftDockWidths();
    void updateRightDockWidths();
    void buildLogDock();
    void setArmPropertiesDockVisible(bool visible);
    void syncTpStrategyPlanningEnvironment();

    QMainWindow* window_ = nullptr;
    QWidget* containerWidget_ = nullptr;
    QDockWidget* logDock_ = nullptr;
    RobotDataManager* dataManager_ = nullptr;
    RobotHandEyeModule* handEyeModule_ = nullptr;
    RobotModelViewerModule* modelViewerModule_ = nullptr;
    RobotDeviceLibraryModule* deviceLibraryModule_ = nullptr;
    RobotPointCloudProcessingModule* pointCloudProcessingModule_ = nullptr;
    RobotTpStrategyModule* tpStrategyModule_ = nullptr;
    RobotProgramExportModule* programExportModule_ = nullptr;
    RobotJunDocument junDocument_;
    QVector<ModuleDock> moduleDocks_;
    QDockWidget* armPropertiesDock_ = nullptr;
    RobotPropertyRouter* propertyRouter_ = nullptr;
    RobotSelectionBroker* selectionBroker_ = nullptr;
    QString displayName_;
    bool dirty_ = false;
    QString documentId_;
};

#endif // _ROBOTVIEW_DOCUMENT_H_
