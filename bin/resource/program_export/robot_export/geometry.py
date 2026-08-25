"""Pose helpers aligned with RobotView export (mm + fixed XYZ WPR degrees)."""

from __future__ import annotations

import math
from typing import Iterable, List, Sequence


def xyzwpr_from_pose_object(pose_obj: dict) -> List[float]:
    values = pose_obj.get("xyzwpr_mm_deg")
    if not values:
        raise ValueError("pose object missing xyzwpr_mm_deg")
    return [float(v) for v in values]


def angle_to_turn(angle_deg: float) -> int:
    if angle_deg >= 0.0:
        return int(math.floor((angle_deg + 180.0) / 360.0))
    return -int(math.floor((-angle_deg + 180.0) / 360.0))


def format_fanuc_xyzwpr(xyzwpr: Sequence[float]) -> tuple:
    return float(xyzwpr[0]), float(xyzwpr[1]), float(xyzwpr[2]), float(xyzwpr[3]), float(xyzwpr[4]), float(xyzwpr[5])


def format_kuka_frame(xyzwpr: Sequence[float]) -> str:
    x, y, z, w, p, r = format_fanuc_xyzwpr(xyzwpr)
    return f"X {x:.3f},Y {y:.3f},Z {z:.3f},A {w:.3f},B {p:.3f},C {r:.3f}"


def format_kuka_pose_ext(xyzwpr: Sequence[float], joints_deg: Sequence[float]) -> str:
    base = format_kuka_frame(xyzwpr)
    if len(joints_deg) <= 6:
        return base
    extra = "".join(f",E{i + 1} {float(joints_deg[i + 6]):.5f}" for i in range(len(joints_deg) - 6))
    return base + extra


def format_kuka_joints(joints_deg: Sequence[float]) -> str:
    labels = ["A1", "A2", "A3", "A4", "A5", "A6", "E1", "E2", "E3", "E4", "E5", "E6"]
    parts = [f"{labels[i]} {float(joints_deg[i]):.5f}" for i in range(len(joints_deg))]
    return "AXIS: " + ",".join(parts)


def safe_program_name(name: str, max_chars: int = 10) -> str:
    for ch in r'-[]/\;,><&*:%=+@!#^()|?^':
        name = name.replace(ch, "")
    if not name:
        name = "Program"
    if name[0].isdigit():
        name = "P" + name
    if len(name) > max_chars:
        name = name[:max_chars]
    return name
