# -*- coding: utf-8 -*-
samples = [
    "远端来的丝冝逝回，坦则两端互相转坑坌一条消杯",
    "seq 与时间戳由本地总线針新分酝，远端的编坷在本进程内没有愝义",
    "JSON 数字",
]
for s in samples:
    for enc in ("gbk", "gb18030", "cp936"):
        try:
            b = s.encode(enc)
        except UnicodeEncodeError as e:
            print(enc, "encode fail", e)
            continue
        try:
            print(enc, "->utf8", b.decode("utf-8"))
        except UnicodeDecodeError as e:
            print(enc, "utf8 fail", e, b[:40])
        try:
            print(enc, "->latin", b.decode("latin1")[:80])
        except Exception as e:
            print("latin", e)
    print("---")
