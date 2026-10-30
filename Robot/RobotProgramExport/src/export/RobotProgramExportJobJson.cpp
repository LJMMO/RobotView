#include "export/RobotProgramExportJobJson.h"

#include <QJsonArray>
#include <QJsonObject>
#include <QVector>

#include <functional>

namespace
{
QJsonArray jointsToJson(const QVector<double>& jointsDeg)
{
    QJsonArray array;
    for (double value : jointsDeg)
    {
        array.append(value);
    }
    return array;
}

QJsonObject poseToJson(const RobotExportPose& pose)
{
    QJsonObject object;
    object.insert(QStringLiteral("xyzwpr_mm_deg"), QJsonArray{
        pose.xMm, pose.yMm, pose.zMm, pose.wDeg, pose.pDeg, pose.rDeg});
    return object;
}

void insertIfNotEmpty(QJsonObject& object, const QString& key, const QString& value)
{
    if (!value.isEmpty())
    {
        object.insert(key, value);
    }
}

void writeInstructionSource(QJsonObject& object, const RobotExportInstruction& instruction)
{
    if (instruction.sourceType.isEmpty() && instruction.sourceName.isEmpty() &&
        instruction.sourcePath.isEmpty() && instruction.sceneObjectId.isEmpty() &&
        instruction.viaSceneObjectId.isEmpty())
    {
        return;
    }

    QJsonObject source;
    insertIfNotEmpty(source, QStringLiteral("type"), instruction.sourceType);
    insertIfNotEmpty(source, QStringLiteral("name"), instruction.sourceName);
    insertIfNotEmpty(source, QStringLiteral("path"), instruction.sourcePath);
    insertIfNotEmpty(source, QStringLiteral("sceneObjectId"), instruction.sceneObjectId);
    insertIfNotEmpty(source, QStringLiteral("viaSceneObjectId"), instruction.viaSceneObjectId);
    object.insert(QStringLiteral("source"), source);
}

void writeMotionTarget(QJsonObject& object, const RobotExportInstruction& instruction)
{
    QJsonObject target;
    target.insert(QStringLiteral("pose"), poseToJson(instruction.pose));
    target.insert(QStringLiteral("joints_deg"), jointsToJson(instruction.jointsDeg));
    object.insert(QStringLiteral("target"), target);
}

void writeMoveCVia(QJsonObject& object, const RobotExportInstruction& instruction)
{
    QJsonObject via;
    via.insert(QStringLiteral("pose"), poseToJson(instruction.viaPose));
    via.insert(QStringLiteral("joints_deg"), jointsToJson(instruction.viaJointsDeg));
    object.insert(QStringLiteral("via"), via);
}

void writePause(QJsonObject& object, const RobotExportInstruction& instruction)
{
    object.insert(QStringLiteral("pause_ms"), instruction.timeMs);
}

void writeSetDo(QJsonObject& object, const RobotExportInstruction& instruction)
{
    QJsonObject signal;
    signal.insert(QStringLiteral("name"), instruction.signal);
    signal.insert(QStringLiteral("value"), instruction.signalValue);
    object.insert(QStringLiteral("signal"), signal);
}

void writeCall(QJsonObject& object, const RobotExportInstruction& instruction)
{
    QJsonObject call;
    insertIfNotEmpty(call, QStringLiteral("programId"), instruction.calledProgramId);
    call.insert(QStringLiteral("programName"), instruction.calledProgramName);
    object.insert(QStringLiteral("call"), call);
}

void writeSetFrame(QJsonObject& object, const RobotExportInstruction& instruction)
{
    QJsonObject frame;
    frame.insert(QStringLiteral("id"), instruction.frameId);
    frame.insert(QStringLiteral("name"), instruction.frameName);
    frame.insert(QStringLiteral("pose"), poseToJson(instruction.framePose));
    object.insert(QStringLiteral("frame"), frame);
}

void writeSetTool(QJsonObject& object, const RobotExportInstruction& instruction)
{
    QJsonObject tool;
    tool.insert(QStringLiteral("id"), instruction.toolId);
    tool.insert(QStringLiteral("name"), instruction.toolName);
    tool.insert(QStringLiteral("pose"), poseToJson(instruction.toolPose));
    object.insert(QStringLiteral("tool"), tool);
}

using InstructionPayloadWriter = void (*)(QJsonObject&, const RobotExportInstruction&);

struct InstructionOpSpec
{
    const char* op;
    InstructionPayloadWriter writePayload;
};

const InstructionOpSpec kInstructionOpSpecs[] = {
    {"MoveJ", writeMotionTarget},
    {"MoveL", writeMotionTarget},
    {"MoveC", writeMoveCVia},
    {"Pause", writePause},
    {"SetDO", writeSetDo},
    {"Call", writeCall},
    {"SetFrame", writeSetFrame},
    {"SetTool", writeSetTool},
};

QJsonObject instructionToJson(const RobotExportInstruction& instruction)
{
    QJsonObject object;
    object.insert(QStringLiteral("op"), instruction.op);
    writeInstructionSource(object, instruction);
    insertIfNotEmpty(object, QStringLiteral("text"), instruction.text);
    if (instruction.comment)
    {
        object.insert(QStringLiteral("comment"), true);
    }

    for (const InstructionOpSpec& spec : kInstructionOpSpecs)
    {
        if (instruction.op == QLatin1String(spec.op))
        {
            spec.writePayload(object, instruction);
            break;
        }
    }

    if (instruction.op == QStringLiteral("MoveC"))
    {
        writeMotionTarget(object, instruction);
    }

    return object;
}

QJsonObject robotToJson(const RobotExportJob& job)
{
    QJsonObject robot;
    robot.insert(QStringLiteral("displayName"), job.robotName);
    robot.insert(QStringLiteral("axes"), job.axes);
    QJsonArray axesType;
    for (const QString& axis : job.axesType)
    {
        axesType.append(axis);
    }
    robot.insert(QStringLiteral("axesType"), axesType);
    return robot;
}

QJsonObject coordinateToJson(const RobotExportJob& job)
{
    QJsonObject coordinate;
    QJsonObject frame = poseToJson(job.frame);
    frame.insert(QStringLiteral("id"), job.frameId);
    frame.insert(QStringLiteral("name"), job.frameName);
    coordinate.insert(QStringLiteral("frame"), frame);
    QJsonObject tool = poseToJson(job.tool);
    tool.insert(QStringLiteral("id"), job.toolId);
    tool.insert(QStringLiteral("name"), job.toolName);
    coordinate.insert(QStringLiteral("tool"), tool);
    coordinate.insert(QStringLiteral("eulerConvention"), QStringLiteral("fixed_xyz_wpr_deg"));
    return coordinate;
}

QJsonObject postprocessorToJson(const RobotExportJob& job)
{
    QJsonObject postprocessor;
    postprocessor.insert(QStringLiteral("id"), job.postProcessorId);
    postprocessor.insert(QStringLiteral("module"), job.postModule);
    postprocessor.insert(QStringLiteral("class"), job.postClass);
    QJsonObject postOptions;
    postOptions.insert(QStringLiteral("jointSpeedPercent"), job.postOptions.jointSpeedPercent);
    postOptions.insert(QStringLiteral("linearSpeedMmSec"), job.postOptions.linearSpeedMmSec);
    postOptions.insert(QStringLiteral("zoneMm"), job.postOptions.zoneMm);
    postprocessor.insert(QStringLiteral("options"), postOptions);
    return postprocessor;
}

QJsonArray programsToJson(const RobotExportJob& job)
{
    QJsonArray programs;
    for (const RobotExportProgram& program : job.programs)
    {
        QJsonObject programObject;
        programObject.insert(QStringLiteral("id"), program.id);
        programObject.insert(QStringLiteral("name"), program.name);
        programObject.insert(QStringLiteral("isMain"), program.isMain);
        QJsonArray instructions;
        for (const RobotExportInstruction& instruction : program.instructions)
        {
            instructions.append(instructionToJson(instruction));
        }
        programObject.insert(QStringLiteral("instructions"), instructions);
        programs.append(programObject);
    }
    return programs;
}
} // namespace

QJsonObject robotProgramExportJobToJson(const RobotExportJob& job)
{
    QJsonObject root;
    root.insert(QStringLiteral("schemaVersion"), job.schemaVersion);

    QJsonObject meta;
    insertIfNotEmpty(meta, QStringLiteral("exportedAt"), job.exportedAtIso);
    meta.insert(QStringLiteral("exporter"), QStringLiteral("RobotProgramExport/2.0"));
    insertIfNotEmpty(meta, QStringLiteral("sourceArmDeviceId"), job.sourceArmDeviceId);
    root.insert(QStringLiteral("meta"), meta);

    root.insert(QStringLiteral("robot"), robotToJson(job));
    root.insert(QStringLiteral("coordinate"), coordinateToJson(job));
    root.insert(QStringLiteral("postprocessor"), postprocessorToJson(job));
    root.insert(QStringLiteral("programs"), programsToJson(job));
    return root;
}
