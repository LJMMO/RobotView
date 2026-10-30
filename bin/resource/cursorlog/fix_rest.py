# -*- coding: utf-8 -*-
from pathlib import Path

def load(path):
    data = Path(path).read_bytes()
    if data.startswith(b"\xef\xbb\xbf"):
        data = data[3:]
    return data.decode("utf-8").splitlines(keepends=True)

def save(path, lines):
    text = "".join(lines)
    Path(path).write_bytes(b"\xef\xbb\xbf" + text.encode("utf-8"))

repls = {
    Path(r"E:\Robot\Robot\RobotMessageBus\inc\msg\RobotUndoTypes.h"): {
        11: "/// 撤销/重做时注入总线的来源标识。录制器与跨进程桥接器跳过它们，避免自我放大。\n",
        18: "/// 机械臂增删的可逆快照：设备 JSON + 程序/坐标系包（不含 Tier2 句柄）。\n",
        29: "/// 单条撤销记录。\n",
        39: "    /// 非对称 inverse：为空则 undo 用 topic + before，redo 用 topic + after。\n",
        60: "/// 撤销栈最大深度；超出时丢弃最早记录，仅保留最近操作。\n",
    },
    Path(r"E:\Robot\Robot\RobotMessageBus\src\msg\RobotMessageBridge.cpp"): {
        127: "    // 远端来的消息不再送回，否则两端会互相转发同一条消息。\n",
        171: "    // seq 与时间戳由本地总线重新分配，远端的编号在本进程内没有意义。\n",
    },
    Path(r"E:\Robot\Robot\RobotMessageBus\src\msg\RobotPayloadCodec.cpp"): {
        92: "    // JSON 数字是 double，53 位以上会丢精度，故 seq 与纳秒时间戳一律存字符串。\n",
        126: '        return fail(QStringLiteral("录制文件的 schemaVersion %1 高于当前支持的 %2")\n',
    },
}

for path, mapping in repls.items():
    lines = load(path)
    # keep original newline style
    nl = "\r\n" if any(l.endswith("\r\n") for l in lines) else "\n"
    for n, text in mapping.items():
        body = text.replace("\n", "").replace("\r", "")
        lines[n - 1] = body + nl
    save(path, lines)
    print("updated", path.name)

# re-bom files edited by the editor if BOM was stripped
for path in (
    Path(r"E:\Robot\Robot\RobotMessageBus\inc\msg\RobotMessageBus.h"),
    Path(r"E:\Robot\Robot\RobotMessageBus\inc\msg\RobotMessageTopics.h"),
):
    data = path.read_bytes()
    if not data.startswith(b"\xef\xbb\xbf"):
        path.write_bytes(b"\xef\xbb\xbf" + data)
        print("bom", path.name)
    else:
        print("bom ok", path.name)
