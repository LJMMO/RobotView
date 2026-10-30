# -*- coding: utf-8 -*-
from pathlib import Path

root = Path(r"E:\Robot\Robot")
exts = {".h", ".hpp", ".cpp", ".c", ".cc"}
fixed = 0
for path in root.rglob("*"):
    if not path.is_file() or path.suffix.lower() not in exts:
        continue
    if any(part in path.parts for part in ("x64d", "x64", "obj", "GeneratedFiles", ".git")):
        continue
    data = path.read_bytes()
    cr = data.count(b"\r")
    lf = data.count(b"\n")
    # Doubled CR before LF: CR ≈ 2 * LF
    if lf == 0 or cr < int(lf * 1.8):
        continue
    bom = data.startswith(b"\xef\xbb\xbf")
    body = data[3:] if bom else data
    text = body.decode("utf-8")
    text = text.replace("\r\n", "\n").replace("\r", "\n")
    out = text.replace("\n", "\r\n").encode("utf-8")
    if bom:
        out = b"\xef\xbb\xbf" + out
    path.write_bytes(out)
    fixed += 1
    print(path)
print("normalized", fixed)
