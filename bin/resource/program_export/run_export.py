#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""RobotView program export runner (standalone, no RoboDK)."""

from __future__ import annotations

import argparse
import json
import os
import sys
import traceback


def main() -> int:
    parser = argparse.ArgumentParser(description="Run RobotView standalone program export")
    parser.add_argument("--job", required=True, help="Path to export_job.json (schema v2)")
    parser.add_argument("--output", required=True, help="Output directory for generated programs")
    parser.add_argument("--manifest", required=True, help="Path to write export_manifest.json")
    args = parser.parse_args()

    resource_dir = os.path.dirname(os.path.abspath(__file__))
    if resource_dir not in sys.path:
        sys.path.insert(0, resource_dir)

    output_dir = os.path.abspath(args.output)
    os.makedirs(output_dir, exist_ok=True)

    with open(args.job, "r", encoding="utf-8") as handle:
        job = json.load(handle)

    from robot_export.engine import export_job

    files = export_job(job, output_dir)
    manifest = {"success": bool(files), "files": files, "schemaVersion": job.get("schemaVersion", 2)}
    with open(args.manifest, "w", encoding="utf-8") as handle:
        json.dump(manifest, handle, indent=2)

    print(f"Generated {len(files)} file(s)")
    for path in files:
        print(path)
    return 0 if files else 2


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception:
        traceback.print_exc()
        sys.exit(1)
