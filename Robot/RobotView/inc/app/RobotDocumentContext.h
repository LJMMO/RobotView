#ifndef _ROBOTVIEW_DOCUMENT_CONTEXT_H_
#define _ROBOTVIEW_DOCUMENT_CONTEXT_H_

#include <QString>

class QMainWindow;
class QWidget;
class RobotApplicationState;
class RobotDataManager;
class RobotDeviceLibraryModule;
class RobotHandEyeModule;
class RobotMessageBus;
class RobotModelViewerModule;
class RobotPointCloudProcessingModule;
class RobotProgramExportModule;
class RobotTpStrategyModule;
class RobotUndoManager;
class RobotDocument;

// 文档装配与模块 wire 回调使用的只读上下文。
class RobotDocumentContext
{
public:
    explicit RobotDocumentContext(RobotDocument& document);

    QMainWindow* window() const;
    QWidget* parentWidget() const;
    RobotDataManager* dataManager() const;
    RobotMessageBus* messageBus() const;
    RobotUndoManager* undoManager() const;
    RobotApplicationState* applicationState() const;
    const QString& documentId() const;

    QString activeArmId() const;

    RobotHandEyeModule* handEyeModule() const;
    RobotModelViewerModule* modelViewerModule() const;
    RobotDeviceLibraryModule* deviceLibraryModule() const;
    RobotPointCloudProcessingModule* pointCloudProcessingModule() const;
    RobotTpStrategyModule* tpStrategyModule() const;
    RobotProgramExportModule* programExportModule() const;

    void markDirty();
    void syncTpStrategyPlanningEnvironment();

private:
    RobotDocument& document_;
};

#endif // _ROBOTVIEW_DOCUMENT_CONTEXT_H_
