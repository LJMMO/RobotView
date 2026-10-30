# -*- coding: utf-8 -*-
from pathlib import Path


def write_utf8_bom(path: Path, text: str) -> None:
    path.write_text("\ufeff" + text, encoding="utf-8")


def patch_arm_frame_page() -> None:
    path = Path(r"E:\Robot\Robot\RobotModelViewer\src\ui\properties\RobotArmFramePropertyPage.cpp")
    text = path.read_text(encoding="utf-8-sig")
    text = text.replace("constexpr double kMetersToMillimeters = 1000.0;\n\n\n\n", "")
    text = text.replace("pose.x * kMetersToMillimeters", "pose.x")
    text = text.replace("pose.y * kMetersToMillimeters", "pose.y")
    text = text.replace("pose.z * kMetersToMillimeters", "pose.z")
    text = text.replace("xSpin_->value() / kMetersToMillimeters", "xSpin_->value()")
    text = text.replace("ySpin_->value() / kMetersToMillimeters", "ySpin_->value()")
    text = text.replace("zSpin_->value() / kMetersToMillimeters", "zSpin_->value()")
    if "kMetersToMillimeters" in text:
        raise RuntimeError("ArmFramePropertyPage still references kMetersToMillimeters")
    write_utf8_bom(path, text)
    print("ArmFramePropertyPage OK")


def rewrite_scene_units() -> None:
    path = Path(r"E:\Robot\Robot\RobotModelViewer\inc\ui\osg\RobotOsgSceneUnits.h")
    write_utf8_bom(
        path,
        """#ifndef _ROBOTMODELVIEWER_OSG_SCENE_UNITS_H_
#define _ROBOTMODELVIEWER_OSG_SCENE_UNITS_H_
#include \"RobotExport.h\"

// OSG 视口、点云、CAD、机械臂位姿、连杆平移和网格 scale 都是毫米。
namespace RobotOsgSceneUnits
{
constexpr const char* kUnitLabel = \"mm\";

// 视口默认尺度（mm）
constexpr double kDefaultViewDistanceMm = 120.0;
constexpr double kMinViewDistanceMm = 10.0;
constexpr float kWorldAxisLengthMm = 80.0f;
}

#endif // _ROBOTMODELVIEWER_OSG_SCENE_UNITS_H_
""",
    )
    print("SceneUnits OK")


def patch_small_comments() -> None:
    path = Path(r"E:\Robot\Robot\RobotTpStrategy\inc\planning\RobotTpStrategyCoordinates.h")
    text = path.read_text(encoding="utf-8-sig")
    text = text.replace("    static constexpr double kMmPerMeter = 1000.0;\n\n", "")
    write_utf8_bom(path, text)
    print("Coordinates header OK")

    path = Path(r"E:\Robot\Robot\RobotPcl\inc\model\RobotPointCloudFeatureBlock.h")
    text = path.read_text(encoding="utf-8-sig")
    text = text.replace(
        "相对高度结果（米）。当前界面不再计算，字段保留给已有数据。",
        "相对高度结果（毫米）。当前界面不再计算，字段保留给已有数据。",
    )
    write_utf8_bom(path, text)
    print("FeatureBlock OK")

    path = Path(r"E:\Robot\Robot\RobotModelViewer\inc\ui\RobotOsgGlCanvas.h")
    text = path.read_text(encoding="utf-8-sig")
    text = text.replace(
        "// poseMm：机械臂基座系末端位姿（m + °）；若提供 armId 则叠到该臂场景位姿上。",
        "// poseMm：机械臂基座系末端位姿（mm + °）；若提供 armId 则叠到该臂场景位姿上。",
    )
    write_utf8_bom(path, text)
    print("GlCanvas OK")


def patch_handeye_locals() -> None:
    path = Path(r"E:\Robot\Robot\RobotCameraCalibration\src\handeye\RobotHandEyeCoordAlign.cpp")
    text = path.read_text(encoding="utf-8-sig")
    text = text.replace("storedMeters", "storedMm")
    write_utf8_bom(path, text)
    print("HandEye locals OK")


def patch_depth_header_comment() -> None:
    path = Path(r"E:\Robot\Robot\RobotPcl\inc\vision\RobotDepthPointCloudBuilder.h")
    if not path.exists():
        print("Depth header missing")
        return
    text = path.read_text(encoding="utf-8-sig")
    text = text.replace("输出坐标为米", "输出坐标为毫米")
    text = text.replace("输出为米", "输出为毫米")
    write_utf8_bom(path, text)
    print("Depth header OK")


def patch_urdf_joint_comment() -> None:
    path = Path(r"E:\Robot\Robot\RobotKinematics\inc\kinematics\RobotUrdfJoint.h")
    if not path.exists():
        return
    text = path.read_text(encoding="utf-8-sig")
    text = text.replace("长度 m", "长度 mm")
    text = text.replace("单位：米", "单位：毫米")
    text = text.replace("SI 米", "毫米")
    write_utf8_bom(path, text)
    print("UrdfJoint OK")


def main() -> None:
    patch_arm_frame_page()
    rewrite_scene_units()
    patch_small_comments()
    patch_handeye_locals()
    patch_depth_header_comment()
    patch_urdf_joint_comment()


if __name__ == "__main__":
    main()
