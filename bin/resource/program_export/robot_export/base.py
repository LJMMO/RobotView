"""Abstract postprocessor interface consumed by run_export.py."""

from __future__ import annotations

from abc import ABC, abstractmethod
from typing import List, Optional, Sequence


class RobotPostBase(ABC):
    PROG_EXT = "txt"
    INCLUDE_SUB_PROGRAMS = True

    def __init__(self, robotpost=None, robotname=None, robot_axes: int = 6, **kwargs):
        self.ROBOT_POST = robotpost
        self.ROBOT_NAME = robotname or "Robot"
        self.nAxes = int(robot_axes)
        self.PROG_FILES: List[str] = []
        self.LOG = ""

    @abstractmethod
    def ProgStart(self, progname: str, new_page: bool = False) -> None:
        raise NotImplementedError

    @abstractmethod
    def ProgFinish(self, progname: str, new_page: bool = False) -> None:
        raise NotImplementedError

    @abstractmethod
    def ProgSave(self, folder: str, progname: str, ask_user: bool = False, show_result: bool = False) -> None:
        raise NotImplementedError

    @abstractmethod
    def MoveJ(self, xyzwpr_mm_deg: Sequence[float], joints_deg: Sequence[float], conf_rlf=None) -> None:
        raise NotImplementedError

    @abstractmethod
    def MoveL(self, xyzwpr_mm_deg: Sequence[float], joints_deg: Sequence[float], conf_rlf=None) -> None:
        raise NotImplementedError

    @abstractmethod
    def MoveC(
        self,
        via_xyzwpr: Sequence[float],
        via_joints_deg: Sequence[float],
        xyzwpr_mm_deg: Sequence[float],
        joints_deg: Sequence[float],
        conf_rlf_1=None,
        conf_rlf_2=None,
    ) -> None:
        raise NotImplementedError

    @abstractmethod
    def setFrame(self, xyzwpr_mm_deg: Sequence[float], frame_id: Optional[int] = None, frame_name: Optional[str] = None) -> None:
        raise NotImplementedError

    @abstractmethod
    def setTool(self, xyzwpr_mm_deg: Sequence[float], tool_id: Optional[int] = None, tool_name: Optional[str] = None) -> None:
        raise NotImplementedError

    def Pause(self, time_ms: int) -> None:
        raise NotImplementedError

    def setDO(self, io_var, io_value) -> None:
        raise NotImplementedError

    def ProgCall(self, program_name: str) -> None:
        raise NotImplementedError

    def RunMessage(self, message: str, iscomment: bool = False) -> None:
        raise NotImplementedError

    def setZoneData(self, zone_mm: float) -> None:
        pass

    def setSpeed(self, speed_mms: float) -> None:
        pass

    def setSpeedJoints(self, speed_degs: float) -> None:
        pass
