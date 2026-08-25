#include "export/RobotProgramExportValidator.h"

#include "app/RobotAppPaths.h"
#include "export/RobotPostProcessorCatalog.h"
#include "export/RobotPythonProcessRunner.h"
#include "simulation/RobotArmFrameKinematics.h"
#include "simulation/RobotArmFrameSet.h"
#include "simulation/RobotMotionInstructionType.h"
#include "simulation/RobotProgramNode.h"
#include "simulation/RobotRobotProgram.h"

#include <QDir>
#include <QFileInfo>
#include <QtGlobal>

namespace
{
constexpr double kPoseToleranceM = 1.0e-6;
constexpr double kAngleToleranceDeg = 1.0e-4;

bool poseIsNearZero(const Pose6d& pose)
{
    return qAbs(pose.x) <= kPoseToleranceM &&
           qAbs(pose.y) <= kPoseToleranceM &&
           qAbs(pose.z) <= kPoseToleranceM &&
           qAbs(pose.rx) <= kAngleToleranceDeg &&
           qAbs(pose.ry) <= kAngleToleranceDeg &&
           qAbs(pose.rz) <= kAngleToleranceDeg;
}

void validateFrameSet(const RobotArmFrameSet& frameSet, QStringList* issues)
{
    for (const RobotArmFrameEntry& entry : frameSet.entries())
    {
        if (RobotArmFrameKinematics::isDefaultToolFrame(entry) && !poseIsNearZero(entry.poseInFlange))
        {
            issues->append(
                QString::fromUtf8(u8"Tool0 工具偏置必须为 0（与法兰重合）。"));
        }
    }
}

void validateInstructionNode(
    const RobotProgramNode& node,
    const RobotArmFrameSet& frameSet,
    QStringList* issues)
{
    if (node.isGroup())
    {
        for (const RobotProgramNode& child : node.children)
        {
            validateInstructionNode(child, frameSet, issues);
        }
        return;
    }

    const RobotMotionInstruction& instruction = node.instruction;
    if (instruction.type == RobotMotionInstructionType::SetUserFrame ||
        instruction.type == RobotMotionInstructionType::SetToolFrame)
    {
        if (instruction.frameEntryId.isEmpty() || !frameSet.findEntry(instruction.frameEntryId))
        {
            issues->append(
                QString::fromUtf8(u8"指令「%1」引用了不存在的坐标系。")
                    .arg(instruction.name.isEmpty() ? robotMotionInstructionTypeLabel(instruction.type)
                                                    : instruction.name));
        }
    }
}
} // namespace

QStringList RobotProgramExportValidator::validate(const RobotProgramExportRequest& request) const
{
    QStringList issues;

    if (!request.arm)
    {
        issues.append(QString::fromUtf8(u8"未指定有效的机械臂设备。"));
    }

    validateFrameSet(request.frameSet, &issues);

    if (request.programSet.programCount() <= 0)
    {
        issues.append(QString::fromUtf8(u8"程序集为空。"));
    }
    else if (request.options.exportActiveProgramOnly)
    {
        if (!request.programSet.activeEntry() || request.programSet.activeProgram().instructionCount() <= 0)
        {
            issues.append(QString::fromUtf8(u8"当前激活程序没有可导出的指令。"));
        }
    }

    if (request.postProcessorId.isEmpty())
    {
        issues.append(QString::fromUtf8(u8"未选择后处理器。"));
    }
    else
    {
        RobotPostProcessorCatalog catalog(
            request.options.postsDirectory.isEmpty() ? RobotPostProcessorCatalog::postsDirectory()
                                                     : request.options.postsDirectory);
        QString catalogError;
        if (!catalog.refresh(&catalogError))
        {
            issues.append(catalogError);
        }
        else if (catalog.findById(request.postProcessorId).id.isEmpty())
        {
            issues.append(QString::fromUtf8(u8"后处理器不存在：%1").arg(request.postProcessorId));
        }
    }

    if (request.outputDirectory.isEmpty())
    {
        issues.append(QString::fromUtf8(u8"未指定输出目录。"));
    }
    else
    {
        QDir outputDir(request.outputDirectory);
        if (!outputDir.exists() && !outputDir.mkpath(QStringLiteral(".")))
        {
            issues.append(QString::fromUtf8(u8"无法创建输出目录：%1").arg(request.outputDirectory));
        }
    }

    const QString pythonExecutable =
        RobotPythonProcessRunner::resolvePythonExecutable(request.options.pythonExecutable);
    if (pythonExecutable.isEmpty() || !QFileInfo::exists(pythonExecutable))
    {
        issues.append(QString::fromUtf8(u8"未找到可用的 Python 解释器，请在导出面板中配置。"));
    }

    const QString runnerScript = request.options.runnerScriptPath.isEmpty()
        ? RobotAppPaths::programExportRunnerScriptPath()
        : request.options.runnerScriptPath;
    if (!QFileInfo::exists(runnerScript))
    {
        issues.append(QString::fromUtf8(u8"导出 Runner 脚本不存在：%1").arg(runnerScript));
    }

    const auto validateProgram = [&](const RobotRobotProgram& program) {
        for (const RobotProgramNode& root : program.roots())
        {
            validateInstructionNode(root, request.frameSet, &issues);
        }
    };

    if (request.options.exportActiveProgramOnly)
    {
        if (const RobotArmProgramEntry* activeEntry = request.programSet.activeEntry())
        {
            validateProgram(activeEntry->program);
        }
    }
    else
    {
        for (const RobotArmProgramEntry& entry : request.programSet.programs())
        {
            validateProgram(entry.program);
        }
    }

    return issues;
}
