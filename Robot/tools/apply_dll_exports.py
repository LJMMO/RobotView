import re
import os

PROJECTS = [
    (r"E:\Robot\Robot\RobotBackend\inc", "ROBOTBACKEND_API"),
    (r"E:\Robot\Robot\RobotFrontendBase\inc", "ROBOTFRONTENDBASE_API"),
    (r"E:\Robot\Robot\RobotCameraCalibration\inc", "ROBOTCAMERACALIBRATION_API"),
    (r"E:\Robot\Robot\RobotOCC\inc", "ROBOTOCC_API"),
    (r"E:\Robot\Robot\RobotKinematics\inc", "ROBOTKINEMATICS_API"),
    (r"E:\Robot\Robot\RobotHandEyeCalibration\inc", "ROBOTHANDEYECALIBRATION_API"),
    (r"E:\Robot\Robot\RobotModelViewer\inc", "ROBOTMODELVIEWER_API"),
    (r"E:\Robot\Robot\RobotDeviceLibrary\inc", "ROBOTDEVICELIBRARY_API"),
]

RETURN_TYPES = (
    r"QString|bool|int|double|void|float|size_t|"
    r"CalibrationType|RobotEulerType|RobotSceneModelKind|RobotDeviceType|"
    r"RobotDataSide|RobotDataKind|RobotTransform3d|RobotArmIkMode|"
    r"RobotArmKinematicsModel|RobotUrdfJointType|RobotJointType|"
    r"RobotOcctFeatureKind|RobotOcctSketchPlaneKind|RobotOcctSketchEntityKind|"
    r"RobotOcctExtrudeDirection|RobotOsgModelKind|RobotOsgModelEditTool|"
    r"RobotOsgCutInteractionMode|RobotOsgFillDirectionMode|RobotMotionInstructionType|"
    r"RobotArmVisualPrimitive|std::shared_ptr<[^>]+>|std::unique_ptr<[^>]+>|"
    r"std::vector<[^>]+>|QList<[^>]+>|QMap<[^>]+>"
)

FUNC_PATTERN = re.compile(
    rf"^({RETURN_TYPES})\s+([A-Za-z_]\w*)\(",
    re.MULTILINE,
)

ENUM_PATTERN = re.compile(
    r"enum class\s+ROBOT\w+_API\s+",
    re.MULTILINE,
)


def strip_enum_api(text: str) -> str:
    return ENUM_PATTERN.sub("enum class ", text)


def export_free_functions(text: str, api: str) -> str:
    def repl(match: re.Match[str]) -> str:
        line = match.group(0)
        if api in line:
            return line
        return f"{match.group(1)} {api} {match.group(2)}("

    return FUNC_PATTERN.sub(repl, text)


for root, api in PROJECTS:
    for dirpath, _, files in os.walk(root):
        for filename in files:
            if not filename.endswith(".h") or filename == "RobotExport.h":
                continue
            path = os.path.join(dirpath, filename)
            with open(path, encoding="utf-8") as handle:
                text = handle.read()
            text = strip_enum_api(text)
            if "RobotExport.h" not in text:
                text = re.sub(
                    r"(#ifndef[^\n]+\n#define[^\n]+\n)",
                    r'\1#include "RobotExport.h"\n',
                    text,
                    count=1,
                )
            if api not in text:
                text = re.sub(
                    r"\b(class|struct)\s+(Robot[A-Za-z0-9_]+)",
                    rf"\1 {api} \2",
                    text,
                )
            text = export_free_functions(text, api)
            with open(path, "w", encoding="utf-8", newline="\n") as handle:
                handle.write(text)

print("done")
