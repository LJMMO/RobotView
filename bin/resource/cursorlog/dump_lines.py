# -*- coding: utf-8 -*-
from pathlib import Path
files = {
    Path(r"E:\Robot\Robot\RobotMessageBus\inc\msg\RobotUndoTypes.h"): [11, 18, 29, 39, 60],
    Path(r"E:\Robot\Robot\RobotMessageBus\src\msg\RobotMessageBridge.cpp"): [127, 171],
    Path(r"E:\Robot\Robot\RobotMessageBus\src\msg\RobotPayloadCodec.cpp"): [92, 126],
}
out = []
for p, nums in files.items():
    lines = p.read_text(encoding="utf-8-sig").splitlines()
    for n in nums:
        line = lines[n - 1]
        out.append(f"==== {p.name}:{n}")
        out.append(line)
        out.append(repr(line))
Path(r"E:\Robot\bin\resource\cursorlog\line_repr.txt").write_text("\n".join(out), encoding="utf-8")
