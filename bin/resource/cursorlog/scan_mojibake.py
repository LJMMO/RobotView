# -*- coding: utf-8 -*-
from pathlib import Path

ROOT = Path(r"E:\Robot\Robot")
SKIP = {"bin", "x64", "x64d", "x64dmiddle", "Debug", "Release", "moc", "GeneratedFiles", ".git"}
EXTS = {".h", ".hpp", ".hh", ".hxx", ".c", ".cc", ".cpp", ".cxx", ".ui", ".qrc", ".inl", ".inc"}
out = []
for p in ROOT.rglob("*"):
    if not p.is_file() or p.suffix.lower() not in EXTS:
        continue
    if any(part in SKIP for part in p.parts):
        continue
    data = p.read_bytes()
    body = data[3:] if data.startswith(b"\xef\xbb\xbf") else data
    text = body.decode("utf-8")
    rel = str(p.relative_to(ROOT))
    for i, line in enumerate(text.splitlines(), 1):
        if "\ufffd" in line or line.count("?") >= 2:
            if any("\u4e00" <= c <= "\u9fff" for c in line) or line.count("?") >= 4:
                codes = " ".join(f"U+{ord(c):04X}" for c in line if ord(c) > 127 or c == "?")
                out.append(f"{rel}:{i}: {line}")
                out.append(f"    {codes}")
Path(r"E:\Robot\bin\resource\cursorlog\mojibake_codes.txt").write_text("\n".join(out), encoding="utf-8")
print("lines", len(out))
