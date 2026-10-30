# -*- coding: utf-8 -*-
from pathlib import Path

ROOT = Path(r"E:\Robot\Robot")
SKIP = {
    "bin", "x64", "x64d", "x64dmiddle", "Debug", "Release",
    "moc", "GeneratedFiles", ".git", "ipch", "SDK",
}
EXTS = {".h", ".hpp", ".hh", ".hxx", ".c", ".cc", ".cpp", ".cxx", ".ui", ".qrc", ".inl", ".inc"}
missing = []
bad = []
fffd = []
q = []
n = 0
for p in ROOT.rglob("*"):
    if not p.is_file() or p.suffix.lower() not in EXTS:
        continue
    if any(part in SKIP for part in p.parts):
        continue
    data = p.read_bytes()
    n += 1
    if not data.startswith(b"\xef\xbb\xbf"):
        missing.append(str(p.relative_to(ROOT)))
        body = data
    else:
        body = data[3:]
        if body.startswith(b"\xef\xbb\xbf"):
            missing.append("DOUBLE " + str(p.relative_to(ROOT)))
    try:
        text = body.decode("utf-8")
    except UnicodeDecodeError as exc:
        bad.append(f"{p.relative_to(ROOT)}: {exc}")
        continue
    if "\ufffd" in text:
        fffd.append(str(p.relative_to(ROOT)))
    for i, line in enumerate(text.splitlines(), 1):
        s = line.strip()
        if s.startswith("//") and s.count("?") >= 4 and not any("\u4e00" <= c <= "\u9fff" for c in s):
            q.append(f"{p.relative_to(ROOT)}:{i}:{s[:80]}")
report = [
    f"files {n}",
    f"missing_bom {len(missing)}",
    *missing[:30],
    f"bad {len(bad)}",
    *bad[:20],
    f"fffd {len(fffd)}",
    *fffd,
    f"qmarks {len(q)}",
    *q,
]
Path(r"E:\Robot\bin\resource\cursorlog\verify_bom.txt").write_text("\n".join(report), encoding="utf-8")
print("\n".join(report[:8]))
