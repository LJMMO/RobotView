#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Robot program export runner for RoboDK post processors."""

from __future__ import annotations

import argparse
import importlib.util
import json
import math
import os
import sys
import traceback


def pose_from_xyzwpr(values):
    from robodk import Mat

    x, y, z, w, p, r = values
    a = math.radians(w)
    b = math.radians(p)
    c = math.radians(r)
    ca = math.cos(a)
    sa = math.sin(a)
    cb = math.cos(b)
    sb = math.sin(b)
    cc = math.cos(c)
    sc = math.sin(c)
    return Mat([
        [cb * ca, ca * sc * sb - cc * sa, sc * sa + cc * ca * sb, x],
        [cb * sa, cc * ca + sc * sb * sa, cc * sb * sa - ca * sc, y],
        [-sb, cb * sc, cc * cb, z],
        [0.0, 0.0, 0.0, 1.0],
    ])


def load_post_module(posts_dir, module_name):
    module_path = os.path.join(posts_dir, module_name + ".py")
    if not os.path.isfile(module_path):
        raise FileNotFoundError(f"Post processor not found: {module_path}")
    spec = importlib.util.spec_from_file_location(module_name, module_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def dispatch_instruction(robot, instruction):
    op = instruction.get("op")
    if op == "RunMessage":
        robot.RunMessage(instruction.get("text", ""), bool(instruction.get("comment", False)))
        return
    if op == "MoveJ":
        pose_vals = instruction["pose_xyzwpr"]["xyzwpr_mm_deg"]
        joints = instruction.get("joints_deg")
        robot.MoveJ(pose_from_xyzwpr(pose_vals), joints, None)
        return
    if op == "MoveL":
        pose_vals = instruction["pose_xyzwpr"]["xyzwpr_mm_deg"]
        joints = instruction.get("joints_deg")
        robot.MoveL(pose_from_xyzwpr(pose_vals), joints, None)
        return
    if op == "MoveC":
        via_vals = instruction["via_pose_xyzwpr"]["xyzwpr_mm_deg"]
        pose_vals = instruction["pose_xyzwpr"]["xyzwpr_mm_deg"]
        via_joints = instruction.get("via_joints_deg")
        joints = instruction.get("joints_deg")
        robot.MoveC(
            pose_from_xyzwpr(via_vals),
            via_joints,
            pose_from_xyzwpr(pose_vals),
            joints,
            None,
            None,
        )
        return
    if op == "Pause":
        robot.Pause(int(instruction.get("time_ms", 1000)))
        return
    if op == "SetDO":
        if hasattr(robot, "setDO"):
            robot.setDO(instruction.get("signal", ""), int(instruction.get("value", 0)))
        else:
            robot.RunMessage(
                f"SetDO {instruction.get('signal', '')}={instruction.get('value', 0)}",
                True,
            )
        return
    if op == "Call":
        program_name = instruction.get("program_name", "SubProgram")
        if hasattr(robot, "ProgCall"):
            robot.ProgCall(program_name)
        else:
            robot.RunMessage(f"CALL {program_name}", True)
        return
    raise ValueError(f"Unsupported instruction op: {op}")


def export_programs(job, posts_dir, output_dir):
    robot_info = job["robot"]
    post_module = load_post_module(posts_dir, robot_info["postModule"])
    robot_class = getattr(post_module, robot_info.get("postClass", "RobotPost"))

    axes_type = robot_info.get("axesType") or ["R"] * int(robot_info.get("axes", 6))
    robot = robot_class(
        robot_info["postModule"],
        robot_info.get("name", "Robot"),
        int(robot_info.get("axes", 6)),
        axes_type=axes_type,
    )

    frame = job.get("frame", {})
    tool = job.get("tool", {})
    frame_vals = frame.get("xyzwpr_mm_deg", [0, 0, 0, 0, 0, 0])
    tool_vals = tool.get("xyzwpr_mm_deg", [0, 0, 0, 0, 0, 0])
    robot.setFrame(
        pose_from_xyzwpr(frame_vals),
        frame.get("id", 0),
        frame.get("name", "World"),
    )
    robot.setTool(
        pose_from_xyzwpr(tool_vals),
        tool.get("id", 1),
        tool.get("name", "Tool0"),
    )

    generated_files = []
    for program in job.get("programs", []):
        program_name = program.get("name") or "Program"
        for instruction in program.get("instructions", []):
            dispatch_instruction(robot, instruction)
        robot.ProgFinish(program_name)
        robot.ProgSave(output_dir, program_name, False, False)
        ext = getattr(robot, "PROG_EXT", "txt")
        candidate = os.path.join(output_dir, f"{program_name}.{ext}")
        if os.path.isfile(candidate):
            generated_files.append(os.path.abspath(candidate))
        elif hasattr(robot, "PROG_FILES"):
            generated_files.extend(os.path.abspath(path) for path in robot.PROG_FILES if os.path.isfile(path))

    return sorted(set(generated_files))


def main():
    parser = argparse.ArgumentParser(description="Run RoboDK post processor export job")
    parser.add_argument("--job", required=True, help="Path to export_job.json")
    parser.add_argument("--posts", required=True, help="Directory containing RoboDK post processors")
    parser.add_argument("--output", required=True, help="Output directory for generated programs")
    parser.add_argument("--manifest", required=True, help="Path to write export_manifest.json")
    args = parser.parse_args()

    posts_dir = os.path.abspath(args.posts)
    output_dir = os.path.abspath(args.output)
    os.makedirs(output_dir, exist_ok=True)
    if posts_dir not in sys.path:
        sys.path.insert(0, posts_dir)

    with open(args.job, "r", encoding="utf-8") as handle:
        job = json.load(handle)

    files = export_programs(job, posts_dir, output_dir)
    manifest = {"success": bool(files), "files": files}
    with open(args.manifest, "w", encoding="utf-8") as handle:
        json.dump(manifest, handle, indent=2)

    print(f"Generated {len(files)} file(s)")
    for path in files:
        print(path)
    return 0 if files else 2


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception:
        traceback.print_exc()
        sys.exit(1)
