# -*- coding: utf-8 -*-
"""Repair truncated UTF-8 in RobotMessageBus, then add UTF-8 BOM to source files."""
from pathlib import Path

ROOT = Path(r"E:\Robot\Robot")
SKIP = {
    "bin", "x64", "x64d", "x64dmiddle", "Debug", "Release",
    "moc", "GeneratedFiles", ".git", "ipch",
}
EXTS = {
    ".h", ".hpp", ".hh", ".hxx", ".c", ".cc", ".cpp", ".cxx",
    ".ui", ".qrc", ".inl", ".inc",
}


def is_cont(b: int) -> bool:
    return 0x80 <= b <= 0xBF


def prev_text(data: bytes, i: int, n: int = 24) -> str:
    chunk = data[max(0, i - n):i]
    while chunk:
        try:
            return chunk.decode("utf-8")
        except UnicodeDecodeError:
            chunk = chunk[1:]
    return ""


def choose(data: bytes, i: int) -> bytes:
    lead = data[i:i + 2]
    nxt = data[i + 3] if i + 3 < len(data) else 0
    prev = prev_text(data, i)
    if lead == bytes((0xE3, 0x80)):
        return bytes((0xE3, 0x80, 0x82))  # 。
    table = {
        bytes((0xE6, 0xAE)): bytes((0xE6, 0xAE, 0xB5)),  # 段
        bytes((0xE8, 0xAE)): bytes((0xE8, 0xAE, 0xA4)),  # 认
        bytes((0xE8, 0xB0)): bytes((0xE8, 0xB0, 0x83)),  # 调
        bytes((0xE2, 0x80)): bytes((0xE2, 0x80, 0x94)),  # —
        bytes((0xE7, 0xA8)): bytes((0xE7, 0xA8, 0x8B)),  # 程
        bytes((0xE6, 0xBA)): bytes((0xE6, 0xBA, 0x90)),  # 源
        bytes((0xE5, 0x90)): bytes((0xE5, 0x90, 0x8C)),  # 同
        bytes((0xE5, 0xA6)): bytes((0xE5, 0xA6, 0x82)),  # 如
        bytes((0xE8, 0xB4)): bytes((0xE8, 0xB4, 0xB9)),  # 费
        bytes((0xE5, 0x9B)): bytes((0xE5, 0x9B, 0x9E)),  # 回
        bytes((0xE7, 0x94)): bytes((0xE7, 0x94, 0xA8)),  # 用
        bytes((0xE7, 0x9A)): bytes((0xE7, 0x9A, 0x84)),  # 的
        bytes((0xE6, 0xA0)): bytes((0xE6, 0xA0, 0x88)),  # 栈
        bytes((0xE5, 0xB8)): bytes((0xE5, 0xB8, 0x83)),  # 布
        bytes((0xE4, 0xBC)): bytes((0xE4, 0xBC, 0x9A)),  # 会
        bytes((0xE5, 0x8F)): bytes((0xE5, 0x8F, 0x91)),  # 发
        bytes((0xE6, 0xAC)): bytes((0xE6, 0xAC, 0xA1)),  # 次
        bytes((0xE5, 0x9C)): bytes((0xE5, 0x9C, 0xA8)),  # 在
        bytes((0xE5, 0xA7)): bytes((0xE5, 0xA7, 0x8B)),  # 始
        bytes((0xE6, 0x97)): bytes((0xE6, 0x97, 0xB6)),  # 时
    }
    if lead in table:
        return table[lead]
    if lead == bytes((0xE6, 0xAD)):
        if nxt in (ord("p"), ord("P")):
            return bytes((0xE6, 0xAD, 0xA4))  # 此
        return bytes((0xE6, 0xAD, 0xA5))  # 步
    if lead == bytes((0xE5, 0xA5)):
        return bytes((0xE5, 0x9C, 0xA8))  # 在
    if lead == bytes((0xE9, 0x80)):
        return bytes((0xE7, 0x94, 0xA8))  # 用
    if lead == bytes((0xE9, 0x81)):
        return bytes((0xE5, 0xA5, 0x97))  # 套
    if lead == bytes((0xE4, 0xB8)):
        by_next = {
            ord("c"): bytes((0xE4, 0xB8, 0xA4)),  # 两
            ord("i"): bytes((0xE4, 0xB8, 0x8D)),  # 不
            ord("t"): bytes((0xE4, 0xB8, 0x8E)),  # 与
            ord("T"): bytes((0xE4, 0xB8, 0xBA)),  # 为
            ord("Q"): bytes((0xE4, 0xB8, 0xAA)),  # 个
            ord("1"): bytes((0xE4, 0xB8, 0x8B)),  # 下
            ord("p"): bytes((0xE4, 0xB8, 0x94)),  # 且
            ord("r"): bytes((0xE4, 0xB8, 0x8E)),  # 与
            ord("l"): bytes((0xE4, 0xB8, 0x8A)),  # 上
            ord("s"): bytes((0xE4, 0xB8, 0xAA)),  # 个
            10: bytes((0xE4, 0xB8, 0xAA)),
            13: bytes((0xE4, 0xB8, 0xAA)),
        }
        if nxt not in by_next:
            raise SystemExit(f"e4b8 next {nxt:#x} prev={prev!r} at {i}")
        return by_next[nxt]
    if lead == bytes((0xEF, 0xBC)):
        if nxt in (ord("*"), ord("#")):
            return bytes((0xEF, 0xBC, 0x8C))  # ，
        if 48 <= nxt <= 57:
            return b"\xef\xbc\x9a%"  # ：%
        if prev.endswith("前置"):
            return bytes((0xEF, 0xBC, 0x9A))  # ：
        if prev.endswith("补录"):
            return bytes((0xEF, 0xBC, 0x8C))  # ，
        return bytes((0xE3, 0x80, 0x82))  # 。
    raise SystemExit(f"unknown lead {lead.hex()} next {nxt:#x} prev={prev!r} at {i}")


def repair_bytes(data: bytes) -> bytes:
    out = bytearray()
    i = 0
    while i < len(data):
        b = data[i]
        if (0xE0 <= b <= 0xEF and i + 2 < len(data)
                and is_cont(data[i + 1]) and data[i + 2] == 0x3F):
            out += choose(data, i)
            i += 3
            continue
        out.append(b)
        i += 1
    out_bytes = bytes(out)
    out_bytes.decode("utf-8")
    return out_bytes


def iter_sources():
    for p in ROOT.rglob("*"):
        if not p.is_file() or p.suffix.lower() not in EXTS:
            continue
        if any(part in SKIP for part in p.parts):
            continue
        yield p


def main():
    repaired = []
    for p in iter_sources():
        data = p.read_bytes()
        body = data[3:] if data.startswith(b"\xef\xbb\xbf") else data
        try:
            body.decode("utf-8")
        except UnicodeDecodeError:
            body = repair_bytes(body)
            repaired.append(p.name)
            if not body.startswith(b"\xef\xbb\xbf"):
                body = b"\xef\xbb\xbf" + body
            p.write_bytes(body)

    bom = 0
    already = 0
    bad = []
    for p in iter_sources():
        data = p.read_bytes()
        if data.startswith(b"\xef\xbb\xbf"):
            body = data[3:]
            already += 1
        else:
            body = data
        try:
            body.decode("utf-8")
        except UnicodeDecodeError as exc:
            bad.append(f"{p}: {exc}")
            continue
        if not data.startswith(b"\xef\xbb\xbf"):
            p.write_bytes(b"\xef\xbb\xbf" + body)
            bom += 1
    report = Path(r"E:\Robot\bin\resource\cursorlog\utf8_bom_report.txt")
    lines = [
        f"repaired {len(repaired)}: {', '.join(repaired)}",
        f"bom_added {bom}",
        f"already_bom {already}",
        f"still_bad {len(bad)}",
        *bad,
    ]
    report.write_text("\n".join(lines), encoding="utf-8")
    print("\n".join(lines[:4]))


if __name__ == "__main__":
    main()
