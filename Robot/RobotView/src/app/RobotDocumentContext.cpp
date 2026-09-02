#include "app/RobotDocumentContext.h"

#include "app/RobotDocument.h"

RobotDocumentContext::RobotDocumentContext(RobotDocument& document)
    : document_(document)
{
}

QMainWindow* RobotDocumentContext::window() const
{
    return document_.window();
}

QWidget* RobotDocumentContext::parentWidget() const
{
    return document_.containerWidget();
}

RobotDataManager* RobotDocumentContext::dataManager() const
{
    return document_.dataManager();
}

RobotMessageBus* RobotDocumentContext::messageBus() const
{
    return document_.messageBus();
}

RobotUndoManager* RobotDocumentContext::undoManager() const
{
    return document_.undoManager();
}

RobotApplicationState* RobotDocumentContext::applicationState() const
{
    return document_.applicationState();
}

const QString& RobotDocumentContext::documentId() const
{
    return document_.documentId();
}

QString RobotDocumentContext::activeArmId() const
{
    return document_.activeArmId();
}

RobotHandEyeModule* RobotDocumentContext::handEyeModule() const
{
    return document_.handEyeModule();
}

RobotModelViewerModule* RobotDocumentContext::modelViewerModule() const
{
    return document_.modelViewerModule();
}

RobotDeviceLibraryModule* RobotDocumentContext::deviceLibraryModule() const
{
    return document_.deviceLibraryModule();
}

RobotPointCloudProcessingModule* RobotDocumentContext::pointCloudProcessingModule() const
{
    return document_.pointCloudProcessingModule();
}

RobotTpStrategyModule* RobotDocumentContext::tpStrategyModule() const
{
    return document_.tpStrategyModule();
}

RobotProgramExportModule* RobotDocumentContext::programExportModule() const
{
    return document_.programExportModule();
}

void RobotDocumentContext::markDirty()
{
    document_.setDirty(true);
}

void RobotDocumentContext::syncTpStrategyPlanningEnvironment()
{
    document_.syncTpStrategyPlanningEnvironment();
}
