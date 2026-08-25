"""Fanuc R-30iA LS postprocessor (standalone, derived from RoboDK Fanuc_R30iA.py)."""

from __future__ import annotations

import math
import os
from typing import List, Optional, Sequence

from robot_export.geometry import angle_to_turn, format_fanuc_xyzwpr, safe_program_name


class RobotPost:
    PROG_EXT = "LS"
    MAX_LINES_X_PROG = 9999
    INCLUDE_SUB_PROGRAMS = True
    JOINT_SPEED = "20%"
    SPEED = "500mm/sec"
    CNT_VALUE = "FINE"
    ACTIVE_UF = 9
    ACTIVE_UT = 9
    SPARE_PR = 9

    def __init__(self, robotpost=None, robotname=None, robot_axes=6, **kwargs):
        self.ROBOT_POST = robotpost
        self.ROBOT_NAME = robotname or "Robot"
        self.nAxes = int(robot_axes)
        self.LINE_COUNT = 0
        self.P_COUNT = 0
        self.nProgs = 0
        self.LBL_ID_COUNT = 0
        self.PROG_FILES: List[str] = []
        self.PROG_NAMES: List[str] = []
        self.PROG_LIST: List[List[str]] = []
        self.PROG_NAME = "unknown"
        self.PROG_NAME_CURRENT = "unknown"
        self.nPages = 0
        self.PROG_NAMES_MAIN: List[str] = []
        self.PROG: List[str] = []
        self.PROG_TARGETS: List[str] = []
        self.LOG = ""
        self.AXES_TYPE = kwargs.get("axes_type") or ["R"] * self.nAxes

    def ProgStart(self, progname: str, new_page: bool = False) -> None:
        progname = safe_program_name(progname)
        progname_i = progname
        if new_page:
            if self.nPages == 0:
                self.PROG_NAMES_MAIN.append(self.PROG_NAME)
                self.nPages += 1
            else:
                progname_i = f"{self.PROG_NAME}{self.nPages}"
                self.nPages += 1
        else:
            self.PROG_NAME = progname
            self.nProgs += 1
            if self.nProgs > 1 and not self.INCLUDE_SUB_PROGRAMS:
                return
        self.PROG_NAME_CURRENT = progname_i
        self.PROG_NAMES.append(progname_i)

    def ProgFinish(self, progname: str, new_page: bool = False) -> None:
        progname = safe_program_name(progname)
        if not new_page:
            self.nPages = 0

        header = f"/PROG  {self.PROG_NAME_CURRENT}\n"
        header += "/ATTR\n"
        header += "OWNER\t\t= MNEDITOR;\n"
        header += 'COMMENT\t\t= "RobotView export";\n'
        header += "PROG_SIZE\t= 0;\n"
        header += "CREATE\t\t= DATE 31-12-14  TIME 12:00:00;\n"
        header += "MODIFIED\t= DATE 31-12-14  TIME 12:00:00;\n"
        header += "FILE_NAME\t= ;\n"
        header += "VERSION\t\t= 0;\n"
        header += f"LINE_COUNT\t= {self.LINE_COUNT};\n"
        header += "MEMORY_SIZE\t= 0;\n"
        header += "PROTECT\t\t= READ_WRITE;\n"
        header += "TCD:  STACK_SIZE\t= 0,\n"
        header += "      TASK_PRIORITY\t= 50,\n"
        header += "      TIME_SLICE\t= 0,\n"
        header += "      BUSY_LAMP_OFF\t= 0,\n"
        header += "      ABORT_REQUEST\t= 0,\n"
        header += "      PAUSE_REQUEST\t= 0;\n"
        header += "DEFAULT_GROUP\t= 1,*,*,*,*,*,*;\n"
        header += "CONTROL_CODE\t= 00000000 00000000;\n"
        header += "/MN"

        self.PROG.insert(0, header)
        self.PROG.append("/POS")
        self.PROG.extend(self.PROG_TARGETS)
        self.PROG.append("/END")
        self.PROG_LIST.append(self.PROG)
        self.PROG = []
        self.PROG_TARGETS = []
        self.LINE_COUNT = 0
        self.P_COUNT = 0
        self.LBL_ID_COUNT = 0

    def ProgSave(self, folder: str, progname: str, ask_user: bool = False, show_result: bool = False) -> None:
        progname = safe_program_name(progname)
        if self.LINE_COUNT > 0:
            self.ProgFinish(progname, False)

        if not folder.endswith(("/", "\\")):
            folder = folder + os.sep

        for index, prog_lines in enumerate(self.PROG_LIST):
            save_name = self.PROG_NAMES[index] if index < len(self.PROG_NAMES) else progname
            file_path = os.path.join(folder, f"{save_name}.{self.PROG_EXT}")
            with open(file_path, "w", encoding="utf-8", newline="\n") as handle:
                for line in prog_lines:
                    handle.write(line)
                    handle.write("\n")
            self.PROG_FILES.append(os.path.abspath(file_path))

        self.PROG_LIST = []
        self.PROG_NAMES = []

    def MoveJ(self, xyzwpr_mm_deg: Sequence[float], joints_deg: Sequence[float], conf_rlf=None) -> None:
        target_id = self._add_target_joints(xyzwpr_mm_deg, joints_deg)
        self._addline(f"P[{target_id}] {self.JOINT_SPEED} {self.CNT_VALUE} ;", "J")

    def MoveL(self, xyzwpr_mm_deg: Sequence[float], joints_deg: Sequence[float], conf_rlf=None) -> None:
        target_id = self._add_target_cartesian(xyzwpr_mm_deg, joints_deg, conf_rlf)
        self._addline(f"P[{target_id}] {self.SPEED} {self.CNT_VALUE} ;", "L")

    def MoveC(
        self,
        via_xyzwpr: Sequence[float],
        via_joints_deg: Sequence[float],
        xyzwpr_mm_deg: Sequence[float],
        joints_deg: Sequence[float],
        conf_rlf_1=None,
        conf_rlf_2=None,
    ) -> None:
        target_id1 = self._add_target_cartesian(via_xyzwpr, via_joints_deg, conf_rlf_1)
        target_id2 = self._add_target_cartesian(xyzwpr_mm_deg, joints_deg, conf_rlf_2)
        self._addline(f"P[{target_id1}] \n       P[{target_id2}] {self.SPEED} {self.CNT_VALUE} ;", "C")

    def setFrame(self, xyzwpr_mm_deg: Sequence[float], frame_id: Optional[int] = None, frame_name: Optional[str] = None) -> None:
        x, y, z, w, p, r = format_fanuc_xyzwpr(xyzwpr_mm_deg)
        if frame_id is None or frame_id < 0:
            values = [x, y, z, w, p, r]
            for i in range(6):
                self._addline(f"PR[{self.SPARE_PR},{i + 1}]={values[i]:.3f} ;")
            self._addline(f"UFRAME[{self.ACTIVE_UF}]=PR[{self.SPARE_PR}] ;")
            self._addline(f"UFRAME_NUM={self.ACTIVE_UF} ;")
        else:
            self.ACTIVE_UF = int(frame_id)
            self._addline(f"UFRAME_NUM={self.ACTIVE_UF} ;")
            self.RunMessage(f"UF{frame_id}:{x:.1f},{y:.1f},{z:.1f},{w:.1f},{p:.1f},{r:.1f}", True)

    def setTool(self, xyzwpr_mm_deg: Sequence[float], tool_id: Optional[int] = None, tool_name: Optional[str] = None) -> None:
        x, y, z, w, p, r = format_fanuc_xyzwpr(xyzwpr_mm_deg)
        if tool_id is None or tool_id < 0:
            values = [x, y, z, w, p, r]
            for i in range(6):
                self._addline(f"PR[{self.SPARE_PR},{i + 1}]={values[i]:.3f} ;")
            self._addline(f"UTOOL[{self.ACTIVE_UT}]=PR[{self.SPARE_PR}] ;")
            self._addline(f"UTOOL_NUM={self.ACTIVE_UT} ;")
        else:
            self.ACTIVE_UT = int(tool_id)
            self._addline(f"UTOOL_NUM={self.ACTIVE_UT} ;")
            self.RunMessage(f"UT{tool_id}:{x:.1f},{y:.1f},{z:.1f},{w:.1f},{p:.1f},{r:.1f}", True)

    def Pause(self, time_ms: int) -> None:
        if time_ms <= 0:
            self._addline("PAUSE ;")
        else:
            self._addline(f"WAIT  {time_ms * 0.001:.2f}(sec) ;")

    def setDO(self, io_var, io_value) -> None:
        if not isinstance(io_var, str):
            io_var = f"DO[{io_var}]"
        if not isinstance(io_value, str):
            io_value = "ON" if int(io_value) > 0 else "OFF"
        self._addline(f"{io_var}={io_value} ;")

    def ProgCall(self, program_name: str) -> None:
        self._addline(f"CALL {safe_program_name(program_name, 12)} ;")

    def RunMessage(self, message: str, iscomment: bool = False) -> None:
        if iscomment:
            for i in range(0, len(message), 20):
                self._addline(f"! {message[i:i + 20]} ;")
        else:
            for i in range(0, len(message), 20):
                self._addline(f"MESSAGE[{message[i:i + 20]}] ;")

    def setZoneData(self, zone_mm: float) -> None:
        if zone_mm < 0:
            self.CNT_VALUE = "FINE"
        else:
            self.CNT_VALUE = f"CNT{round(min(zone_mm, 100.0))}"

    def setSpeed(self, speed_mms: float) -> None:
        self.SPEED = f"{max(speed_mms, 0.01):.0f}mm/sec"
        self.JOINT_SPEED = f"{max(min(100.0 * speed_mms / 5000.0, 100.0), 1):.0f}%"

    def setSpeedJoints(self, speed_degs: float) -> None:
        self.JOINT_SPEED = f"{max(min(100.0 * speed_degs / 200.0, 100.0), 1):.0f}%"

    def _addline(self, newline: str, movetype: str = " ") -> None:
        self.LINE_COUNT += 1
        self.PROG.append(f"{self.LINE_COUNT:4d}:{movetype} {newline}")

    def _addline_targets(self, newline: str) -> None:
        self.PROG_TARGETS.append(newline)

    def _add_target_joints(self, xyzwpr_mm_deg: Sequence[float], joints_deg: Sequence[float]) -> int:
        self.P_COUNT += 1
        self._addline_targets(f"P[{self.P_COUNT}]{{")
        self._addline_targets("   GP1:")
        self._addline_targets(f"    UF : {self.ACTIVE_UF}, UT : {self.ACTIVE_UT},")
        self._addline_targets(
            f"\tJ1=    {joints_deg[0]:.3f} deg,\tJ2=    {joints_deg[1]:.3f} deg,\tJ3=    {joints_deg[2]:.3f} deg,"
        )
        self._addline_targets(
            f"\tJ4=    {joints_deg[3]:.3f} deg,\tJ5=    {joints_deg[4]:.3f} deg,\tJ6=    {joints_deg[5]:.3f} deg"
        )
        self._addline_targets("};")
        return self.P_COUNT

    def _add_target_cartesian(self, xyzwpr_mm_deg: Sequence[float], joints_deg: Sequence[float], conf_rlf=None) -> int:
        x, y, z, w, p, r = format_fanuc_xyzwpr(xyzwpr_mm_deg)
        config = ["N", "U", "T"]
        if conf_rlf is not None:
            if conf_rlf[2] > 0:
                config[0] = "F"
            if conf_rlf[1] > 0:
                config[1] = "D"
            if conf_rlf[0] > 0:
                config[2] = "B"
        turn_j1 = angle_to_turn(float(joints_deg[0]))
        turn_j4 = angle_to_turn(float(joints_deg[3]))
        turn_j6 = angle_to_turn(float(joints_deg[5]))
        self.P_COUNT += 1
        self._addline_targets(f"P[{self.P_COUNT}]{{")
        self._addline_targets("   GP1:")
        self._addline_targets(
            f"    UF : {self.ACTIVE_UF}, UT : {self.ACTIVE_UT},        CONFIG : '{config[0]} {config[1]} {config[2]}, {turn_j1}, {turn_j4}, {turn_j6}',"
        )
        self._addline_targets(f"\tX ={x:10.3f}  mm,\tY ={y:10.3f}  mm,\tZ ={z:10.3f}  mm,")
        self._addline_targets(f"\tW ={w:10.3f} deg,\tP ={p:10.3f} deg,\tR ={r:10.3f} deg")
        self._addline_targets("};")
        return self.P_COUNT
