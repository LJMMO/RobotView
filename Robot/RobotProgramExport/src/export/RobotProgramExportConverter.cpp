#include "export/RobotProgramExportConverter.h"

#include "export/RobotProgramKinematicsResolver.h"
#include "export/RobotPostProcessorCatalog.h"

#include "device/RobotArmDevice.h"
#include "simulation/RobotArmProgramSet.h"
#include "simulation/RobotMotionInstructionType.h"
#include "simulation/RobotProgramNode.h"

#include <QDateTime>

namespace
{
void appendInstructionsFromNode(
    const RobotProgramNode& node,
    const QVector<int>& pathPrefix,
    RobotExportProgram* outProgram,
    RobotProgramKinematicsResolver& resolver,
    const RobotArmProgramSet& programSet,
    QStringList* warnings,
    QString* errorMessage)
{
    if (node.isGroup())
    {
        for (int index = 0; index < node.children.size(); ++index)
        {
            QVector<int> childPath = pathPrefix;
            childPath.push_back(index);
            appendInstructionsFromNode(
                node.children.at(index),
                childPath,
                outProgram,
                resolver,
                programSet,
                warnings,
                errorMessage);
            if (errorMessage && !errorMessage->isEmpty())
            {
                return;
            }
        }
        return;
    }

    RobotExportInstruction exportInstruction;
    RobotMotionInstruction instruction = node.instruction;
    exportInstruction.sourceType = robotMotionInstructionTypeLabel(instruction.type);
    exportInstruction.sourceName = instruction.name;
    exportInstruction.sourcePath = RobotRobotProgram::pathToString(pathPrefix);
    exportInstruction.sceneObjectId = instruction.sceneObjectId;
    exportInstruction.viaSceneObjectId = instruction.viaSceneObjectId;
    if (instruction.type == RobotMotionInstructionType::Call && !instruction.calledProgramId.isEmpty())
    {
        if (const RobotArmProgramEntry* target = programSet.findEntry(instruction.calledProgramId))
        {
            exportInstruction.calledProgramName = target->name;
            exportInstruction.calledProgramId = instruction.calledProgramId;
        }
        else
        {
            exportInstruction.calledProgramName = instruction.calledProgramId;
            exportInstruction.calledProgramId = instruction.calledProgramId;
        }
    }

    if (instruction.type == RobotMotionInstructionType::SetUserFrame ||
        instruction.type == RobotMotionInstructionType::SetToolFrame)
    {
        resolver.applyFrameInstruction(instruction);
    }

    if (!resolver.resolveInstruction(instruction, &exportInstruction, errorMessage))
    {
        if (errorMessage)
        {
            const QString pathText = RobotRobotProgram::pathToString(pathPrefix);
            *errorMessage = QString::fromUtf8(u8"指令 %1（路径 %2）：%3")
                                .arg(instruction.name.isEmpty() ? robotMotionInstructionTypeLabel(instruction.type)
                                                                : instruction.name,
                                     pathText,
                                     *errorMessage);
        }
        return;
    }

    if (instruction.type == RobotMotionInstructionType::Call)
    {
        if (exportInstruction.calledProgramName.isEmpty() && warnings)
        {
            warnings->append(QString::fromUtf8(u8"Call 指令缺少有效子程序：%1").arg(instruction.name));
        }
        exportInstruction.calledProgramName =
            exportInstruction.calledProgramName.isEmpty() ? instruction.name : exportInstruction.calledProgramName;
    }

    outProgram->instructions.push_back(exportInstruction);
}
} // namespace

bool RobotProgramExportConverter::convertProgram(
    const RobotArmProgramEntry& entry,
    bool isMain,
    const RobotProgramExportRequest& request,
    RobotProgramKinematicsResolver& resolver,
    RobotExportProgram* outProgram,
    QStringList* warnings,
    QString* errorMessage) const
{
    if (!outProgram)
    {
        return false;
    }

    outProgram->id = entry.id;
    outProgram->name = entry.name;
    outProgram->isMain = isMain;
    resolver.resetFrameContext();

    for (int index = 0; index < entry.program.roots().size(); ++index)
    {
        QVector<int> pathPrefix;
        pathPrefix.push_back(index);
        appendInstructionsFromNode(
            entry.program.roots().at(index),
            pathPrefix,
            outProgram,
            resolver,
            request.programSet,
            warnings,
            errorMessage);
        if (errorMessage && !errorMessage->isEmpty())
        {
            return false;
        }
    }

    if (outProgram->instructions.isEmpty())
    {
        if (errorMessage)
        {
            *errorMessage = QString::fromUtf8(u8"程序「%1」没有可导出的指令。").arg(entry.name);
        }
        return false;
    }

    return true;
}

bool RobotProgramExportConverter::convert(
    const RobotProgramExportRequest& request,
    const RobotPostProcessorCatalog& catalog,
    RobotExportJob* outJob,
    QStringList* warnings,
    QString* errorMessage) const
{
    if (!outJob)
    {
        return false;
    }

    const RobotPostProcessorInfo postInfo = catalog.findById(request.postProcessorId);
    if (postInfo.id.isEmpty())
    {
        if (errorMessage)
        {
            *errorMessage = QString::fromUtf8(u8"未找到后处理器：%1").arg(request.postProcessorId);
        }
        return false;
    }

    if (!request.arm)
    {
        if (errorMessage)
        {
            *errorMessage = QString::fromUtf8(u8"导出需要有效的机械臂设备以计算关节角。");
        }
        return false;
    }

    const std::vector<double> savedJointValues = request.arm->jointValues();

    outJob->schemaVersion = 2;
    outJob->exportedAtIso = QDateTime::currentDateTime().toString(Qt::ISODate);
    outJob->sourceArmDeviceId = request.armDeviceId;
    outJob->robotName = request.armDisplayName.isEmpty() ? request.arm->name() : request.armDisplayName;
    outJob->axes = static_cast<int>(request.arm->actuatedJointCount());
    outJob->axesType = QStringList();
    for (int index = 0; index < outJob->axes; ++index)
    {
        outJob->axesType.push_back(request.arm->jointIsPrismaticAt(static_cast<size_t>(index)) ? QStringLiteral("L")
                                                                                              : QStringLiteral("R"));
    }
    outJob->postProcessorId = postInfo.id;
    outJob->postModule = postInfo.moduleName.isEmpty() ? postInfo.id : postInfo.moduleName;
    outJob->postClass = postInfo.className.isEmpty() ? QStringLiteral("RobotPost") : postInfo.className;
    outJob->postOptions.jointSpeedPercent = 20.0;
    outJob->postOptions.linearSpeedMmSec = 500.0;
    outJob->postOptions.zoneMm = -1.0;

    const RobotArmFrameEntry* activeUser = request.frameSet.findEntry(request.frameSet.activeUserFrameId());
    const RobotArmFrameEntry* activeTool = request.frameSet.findEntry(request.frameSet.activeToolFrameId());
    if (activeUser)
    {
        outJob->frame = RobotProgramKinematicsResolver::poseToExportPose(activeUser->poseInWorld);
        outJob->frameId = activeUser->controllerIndex;
        outJob->frameName = activeUser->name;
    }
    else
    {
        outJob->frame = request.options.frame;
    }
    if (activeTool)
    {
        outJob->tool = RobotProgramKinematicsResolver::poseToExportPose(activeTool->poseInFlange);
        outJob->toolId = activeTool->controllerIndex;
        outJob->toolName = activeTool->name;
    }
    else
    {
        outJob->tool = request.options.tool;
    }
    outJob->programs.clear();

    RobotProgramKinematicsResolver resolver(request.arm, request.frameSet);

    const auto restoreJoints = [&]() {
        request.arm->setJointValues(savedJointValues);
    };

    if (request.options.exportActiveProgramOnly)
    {
        const RobotArmProgramEntry* activeEntry = request.programSet.activeEntry();
        if (!activeEntry)
        {
            if (errorMessage)
            {
                *errorMessage = QString::fromUtf8(u8"当前没有激活程序。");
            }
            restoreJoints();
            return false;
        }

        RobotExportProgram program;
        if (!convertProgram(*activeEntry, true, request, resolver, &program, warnings, errorMessage))
        {
            restoreJoints();
            return false;
        }
        if (!request.mainProgramName.isEmpty())
        {
            program.name = request.mainProgramName;
        }
        outJob->programs.push_back(program);
        restoreJoints();
        return true;
    }

    for (const RobotArmProgramEntry& entry : request.programSet.programs())
    {
        RobotExportProgram program;
        const bool isMain = entry.id == RobotArmProgramSet::mainProgramId();
        if (!convertProgram(entry, isMain, request, resolver, &program, warnings, errorMessage))
        {
            restoreJoints();
            return false;
        }
        if (isMain && !request.mainProgramName.isEmpty())
        {
            program.name = request.mainProgramName;
        }
        outJob->programs.push_back(program);
    }

    restoreJoints();
    return !outJob->programs.isEmpty();
}
