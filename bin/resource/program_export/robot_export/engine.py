"""Export engine: load v2 JSON job and drive standalone postprocessors."""

from __future__ import annotations

import importlib
from typing import Any, Dict, List, Sequence


def _load_post_class(module_name: str, class_name: str = "RobotPost"):
    module = importlib.import_module(module_name)
    return getattr(module, class_name)


def _xyzwpr_from_target(target: dict) -> List[float]:
    pose = target.get("pose") or target.get("pose_xyzwpr") or {}
    values = pose.get("xyzwpr_mm_deg")
    if not values and "xyzwpr_mm_deg" in target:
        values = target["xyzwpr_mm_deg"]
    if not values:
        raise ValueError("instruction target missing pose xyzwpr_mm_deg")
    return [float(v) for v in values]


def _joints_from_target(target: dict) -> List[float]:
    values = target.get("joints_deg")
    if values is None:
        return []
    return [float(v) for v in values]


def _read_pose_section(job: dict, *keys: str) -> List[float]:
    for key in keys:
        section = job.get(key)
        if not section:
            continue
        values = section.get("xyzwpr_mm_deg")
        if values:
            return [float(v) for v in values]
    coordinate = job.get("coordinate") or {}
    for name in keys:
        section = coordinate.get(name)
        if section:
            values = section.get("xyzwpr_mm_deg")
            if values:
                return [float(v) for v in values]
    return [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]


def _normalize_instruction(raw: dict) -> dict:
    """Accept schema v2 and legacy v1 flat fields."""
    op = raw.get("op")
    normalized = {"op": op}

    if raw.get("source"):
        normalized["source"] = raw["source"]
    if raw.get("text") is not None:
        normalized["text"] = raw["text"]
    if raw.get("comment"):
        normalized["comment"] = True

    if op in ("MoveJ", "MoveL", "MoveC"):
        if raw.get("target"):
            normalized["target"] = raw["target"]
        else:
            normalized["target"] = {
                "pose": raw.get("pose_xyzwpr") or {"xyzwpr_mm_deg": raw.get("pose", {}).get("xyzwpr_mm_deg", [])},
                "joints_deg": raw.get("joints_deg", []),
            }
        if op == "MoveC":
            if raw.get("via"):
                normalized["via"] = raw["via"]
            else:
                normalized["via"] = {
                    "pose": raw.get("via_pose_xyzwpr") or {},
                    "joints_deg": raw.get("via_joints_deg", []),
                }
    elif op == "Pause":
        normalized["pause_ms"] = raw.get("pause_ms", raw.get("time_ms", 1000))
    elif op == "SetDO":
        if isinstance(raw.get("signal"), dict):
            normalized["signal"] = raw["signal"]
        else:
            normalized["signal"] = {"name": raw.get("signal", ""), "value": raw.get("value", 0)}
    elif op == "Call":
        if raw.get("call"):
            normalized["call"] = raw["call"]
        else:
            normalized["call"] = {"programName": raw.get("program_name", "SubProgram")}
    elif op == "SetFrame":
        normalized["frame"] = raw.get("frame") or {
            "id": raw.get("frame_id", 0),
            "name": raw.get("frame_name", "World"),
            "pose": raw.get("frame_pose") or {"xyzwpr_mm_deg": raw.get("frame", [])},
        }
    elif op == "SetTool":
        normalized["tool"] = raw.get("tool") or {
            "id": raw.get("tool_id", 1),
            "name": raw.get("tool_name", "Tool0"),
            "pose": raw.get("tool_pose") or {"xyzwpr_mm_deg": raw.get("tool", [])},
        }
    return normalized


def _dispatch(robot, instruction: dict) -> None:
    op = instruction["op"]
    if op == "RunMessage":
        robot.RunMessage(instruction.get("text", ""), bool(instruction.get("comment", False)))
        return
    if op == "MoveJ":
        target = instruction["target"]
        robot.MoveJ(_xyzwpr_from_target(target), _joints_from_target(target))
        return
    if op == "MoveL":
        target = instruction["target"]
        robot.MoveL(_xyzwpr_from_target(target), _joints_from_target(target))
        return
    if op == "MoveC":
        via = instruction["via"]
        target = instruction["target"]
        robot.MoveC(
            _xyzwpr_from_target(via),
            _joints_from_target(via),
            _xyzwpr_from_target(target),
            _joints_from_target(target),
        )
        return
    if op == "Pause":
        robot.Pause(int(instruction.get("pause_ms", 1000)))
        return
    if op == "SetDO":
        signal = instruction.get("signal") or {}
        robot.setDO(signal.get("name", ""), int(signal.get("value", 0)))
        return
    if op == "Call":
        call = instruction.get("call") or {}
        name = call.get("programName") or call.get("program_name") or "SubProgram"
        if hasattr(robot, "ProgCall"):
            robot.ProgCall(name)
        else:
            robot.RunMessage(f"CALL {name}", True)
        return
    if op == "SetFrame":
        frame = instruction.get("frame") or {}
        pose = frame.get("pose") or {}
        values = pose.get("xyzwpr_mm_deg") or [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        robot.setFrame(values, frame.get("id", 0), frame.get("name", "World"))
        return
    if op == "SetTool":
        tool = instruction.get("tool") or {}
        pose = tool.get("pose") or {}
        values = pose.get("xyzwpr_mm_deg") or [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        robot.setTool(values, tool.get("id", 1), tool.get("name", "Tool0"))
        return
    raise ValueError(f"Unsupported instruction op: {op}")


def export_job(job: dict, output_dir: str) -> List[str]:
    robot_info = job.get("robot") or {}
    post_info = job.get("postprocessor") or {}
    if not post_info and robot_info:
        post_info = {
            "module": robot_info.get("postModule"),
            "class": robot_info.get("postClass", "RobotPost"),
        }

    module_name = post_info.get("module")
    if not module_name:
        post_id = post_info.get("id", "fanuc_r30ia")
        module_name = f"robot_export.{post_id}"

    class_name = post_info.get("class", "RobotPost")
    post_class = _load_post_class(module_name, class_name)

    axes_type = robot_info.get("axesType") or ["R"] * int(robot_info.get("axes", 6))
    robot = post_class(
        post_info.get("id") or module_name,
        robot_info.get("displayName") or robot_info.get("name", "Robot"),
        int(robot_info.get("axes", 6)),
        axes_type=axes_type,
    )

    options = post_info.get("options") or {}
    if "zoneMm" in options:
        robot.setZoneData(float(options["zoneMm"]))
    if "linearSpeedMmSec" in options:
        robot.setSpeed(float(options["linearSpeedMmSec"]))
    if "jointSpeedPercent" in options:
        robot.setSpeedJoints(float(options["jointSpeedPercent"]) * 2.0)

    frame_vals = _read_pose_section(job, "frame")
    tool_vals = _read_pose_section(job, "tool")
    coordinate = job.get("coordinate") or {}
    frame_meta = coordinate.get("frame") or job.get("frame") or {}
    tool_meta = coordinate.get("tool") or job.get("tool") or {}
    robot.setFrame(frame_vals, frame_meta.get("id", 0), frame_meta.get("name", "World"))
    robot.setTool(tool_vals, tool_meta.get("id", 1), tool_meta.get("name", "Tool0"))

    generated: List[str] = []
    for program in job.get("programs", []):
        program_name = program.get("name") or "Program"
        robot.ProgStart(program_name)
        for raw_instruction in program.get("instructions", []):
            _dispatch(robot, _normalize_instruction(raw_instruction))
        robot.ProgFinish(program_name)
        robot.ProgSave(output_dir, program_name, False, False)
        if getattr(robot, "PROG_FILES", None):
            generated.extend(robot.PROG_FILES)
            robot.PROG_FILES = []

    return sorted(set(generated))
