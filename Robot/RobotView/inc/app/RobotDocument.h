#ifndef _ROBOTVIEW_DOCUMENT_H_

#define _ROBOTVIEW_DOCUMENT_H_



#include "msg/RobotPropertyPayload.h"



#include <QObject>

#include <QString>

#include <QStringList>

#include <QVector>



#include <functional>

#include <memory>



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

class RobotMessageBus;

class RobotProgramExportModule;

class RobotUndoManager;

class RobotApplicationState;

class RobotWorkspaceModule;

class RobotDocumentContext;

class RobotMessageStationBundle;



enum class WorkspaceModuleKind

{

    HandEye,

    ModelViewer,

    DeviceLibrary,

    PointCloudProcessing,

    TpStrategy,

    ProgramExport,

};



enum class WorkspaceModuleCapability : quint32

{

    Lifecycle = 1 << 0,

    ProjectIO = 1 << 1,

    NeedsDataManager = 1 << 2,

    NeedsMessageBus = 1 << 3,

    NeedsUndo = 1 << 4,

    ProvidesCentral = 1 << 5,

    PersistsSettings = 1 << 6,

};



struct WorkspaceModuleEntry

{

    WorkspaceModuleKind kind = WorkspaceModuleKind::HandEye;

    std::function<RobotWorkspaceModule*(QWidget* parent)> factory;

    RobotWorkspaceModule* module = nullptr;

    WorkspaceModuleCapability capabilities = WorkspaceModuleCapability::Lifecycle;

    int projectIoOrder = 0;

    int dockBuildOrder = 0;

    std::function<void(RobotDocumentContext&)> wire;

    std::function<void(RobotDocumentContext&)> onDestroy;

};



// 一个独立工作区文档：拥有自己的数据管理器、功能模块、dock 布局与 .jun 工程状态。

class RobotDocument : public QObject

{

    Q_OBJECT



public:

    explicit RobotDocument(QObject* parent = nullptr);

    ~RobotDocument() override;



    QMainWindow* window() const { return window_; }

    QWidget* containerWidget() const { return containerWidget_; }



    RobotDataManager* dataManager() const { return dataManager_; }

    RobotMessageBus* messageBus() const { return messageBus_; }

    RobotUndoManager* undoManager() const { return undoManager_; }

    RobotApplicationState* applicationState() const { return applicationState_.get(); }

    const QString& documentId() const { return documentId_; }

    QString activeArmId() const;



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

    void applyAlwaysVisibleInterfaces();

    QStringList viewerLeftDockTitles() const;

    void saveSettings();



    bool saveProjectAs(const QString& filePath, QString& errorMessage);

    bool openProject(const QString& filePath, QString& errorMessage);

    QString currentProjectPath() const { return currentProjectPath_; }

    bool hasProjectPath() const { return !currentProjectPath_.isEmpty(); }



    void attachSharedLogPanel(QWidget* panel);

    void detachSharedLogPanel();

    QDockWidget* logDock() const { return logDock_; }



signals:

    void displayNameChanged(const QString& name);

    void dirtyChanged(bool dirty);



private:

    friend class RobotDocumentContext;



    struct ModuleDock

    {

        QDockWidget* dock = nullptr;

        RobotWorkspaceModule* module = nullptr;

        QString dockId;

        int preferredWidth = 320;

        Qt::DockWidgetArea area = Qt::LeftDockWidgetArea;

        QString tabGroup;

    };



    using ProjectPreResetHook = std::function<void()>;



    void setupModules();

    void registerWorkspaceModuleDescriptors();

    void createWorkspaceModules();

    void assignTypedModulePointer(WorkspaceModuleEntry& entry);

    void wireCommonModules();

    void wireModuleSpecific();

    void connectModules();

    void buildModuleDocks();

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

    void resetProject();



    void forEachModule(

        WorkspaceModuleCapability required,

        const std::function<void(RobotWorkspaceModule&)>& fn) const;

    void forEachModuleReverse(

        WorkspaceModuleCapability required,

        const std::function<void(RobotWorkspaceModule&)>& fn) const;

    void forEachModuleOrdered(

        WorkspaceModuleCapability required,

        bool reverse,

        const std::function<void(RobotWorkspaceModule&)>& fn) const;

    void forEachDockBuildEntry(const std::function<void(const WorkspaceModuleEntry&)>& fn) const;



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

    QVector<WorkspaceModuleEntry> workspaceModules_;

    QVector<ModuleDock> moduleDocks_;

    QDockWidget* armPropertiesDock_ = nullptr;

    RobotMessageBus* messageBus_ = nullptr;

    RobotUndoManager* undoManager_ = nullptr;

    std::unique_ptr<RobotMessageStationBundle> stationBundle_;

    std::unique_ptr<RobotApplicationState> applicationState_;

    ProjectPreResetHook projectPreResetHook_;

    QString currentProjectPath_;

    QString displayName_;

    bool dirty_ = false;

    QString documentId_;

};



#endif // _ROBOTVIEW_DOCUMENT_H_


