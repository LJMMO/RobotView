# -*- coding: utf-8 -*-
"""Bulk rename stale *Meters identifiers to *Mm across Robot sources."""
from __future__ import annotations

import os
from pathlib import Path

ROOT = Path(r"E:\Robot\Robot")
EXTS = {".h", ".hpp", ".cpp", ".c", ".cc"}

# Longer keys first to avoid partial collisions.
REPLACEMENTS = [
    # Hand-eye
    ("storedTransformInMeters", "storedTransformMm"),
    ("gripperInBaseMeters", "gripperInBaseMm"),
    # Trajectory / coordinates
    ("shapePointMmToWorldMeters", "shapePointMmToWorldMm"),
    ("worldPointMeters", "worldPointMm"),
    ("previewPosesMeters", "previewPosesMm"),
    ("worldPoseMeters", "worldPoseMm"),
    ("robotPoseMeters", "robotPoseMm"),
    ("modelPoseMeters", "modelPoseMm"),
    ("approachMeters", "approachMm"),
    ("machiningMeters", "machiningMm"),
    ("retractMeters", "retractMm"),
    ("beforePoseMeters", "beforePoseMm"),
    ("afterPoseMeters", "afterPoseMm"),
    ("outPoseMeters", "outPoseMm"),
    ("posesMeters", "posesMm"),
    ("poseMeters", "poseMm"),
    # Feature / PCL (values already mm; keep true-meter depth range names)
    ("neighborhoodRadiusMeters", "neighborhoodRadiusMm"),
    ("featureExcludeRadiusMeters", "featureExcludeRadiusMm"),
    ("featureDepthMeters", "featureDepthMm"),
    ("bodyDepthMeters", "bodyDepthMm"),
    ("relativeHeightMeters", "relativeHeightMm"),
    ("kFeatureCoincidenceMeters", "kFeatureCoincidenceMm"),
    ("distanceMeters", "distanceMm"),
    ("meshStepMeters", "meshStepMm"),
    ("rmsMeters", "rmsMm"),
    ("radiusMeters", "radiusMm"),
    ("voxelLeafSizeMeters", "voxelLeafSizeMm"),
    ("normalizeImportedCloudToMeters", "normalizeImportedCloudToMillimeters"),
    ("normalizeToMeters", "normalizeToMillimeters"),
    # Kinematics / display
    ("positionToleranceMeters", "positionToleranceMm"),
    ("jointOriginMeters", "jointOriginMm"),
    ("transformUrdfMetersToSceneMm", "passThroughMmTransform"),
    ("buildOsgNodeFromTriangleMeshMeters", "buildOsgNodeFromTriangleMeshMm"),
    ("verticesMeters", "verticesMm"),
    # Export / comments leftovers
    ("poseMeters", "poseMm"),  # redundant safety
]

# Metadata key renames (string literals)
STRING_REPLACEMENTS = [
    ('"X_m"', '"X_mm"'),
    ('"Y_m"', '"Y_mm"'),
    ('"Z_m"', '"Z_mm"'),
    ('QStringLiteral("X_m")', 'QStringLiteral("X_mm")'),
    ('QStringLiteral("Y_m")', 'QStringLiteral("Y_mm")'),
    ('QStringLiteral("Z_m")', 'QStringLiteral("Z_mm")'),
    ('QStringLiteral("_x_m")', 'QStringLiteral("_x_mm")'),
    ('QStringLiteral("_y_m")', 'QStringLiteral("_y_mm")'),
    ('QStringLiteral("_z_m")', 'QStringLiteral("_z_mm")'),
]


def should_skip(path: Path) -> bool:
    parts = set(path.parts)
    return any(p in parts for p in ("x64d", "x64", "obj", "GeneratedFiles", ".git"))


def main() -> None:
    changed_files = 0
    total_hits = 0
    for path in ROOT.rglob("*"):
        if not path.is_file() or path.suffix.lower() not in EXTS or should_skip(path):
            continue
        raw = path.read_bytes()
        # Preserve UTF-8 BOM if present
        bom = raw.startswith(b"\xef\xbb\xbf")
        text = raw.decode("utf-8-sig")
        original = text
        for old, new in REPLACEMENTS:
            if old in text:
                count = text.count(old)
                text = text.replace(old, new)
                total_hits += count
        for old, new in STRING_REPLACEMENTS:
            if old in text:
                count = text.count(old)
                text = text.replace(old, new)
                total_hits += count
        if text != original:
            out = ("\ufeff" + text) if bom else text
            path.write_text(out, encoding="utf-8")
            changed_files += 1
            print(f"updated: {path}")
    print(f"DONE files={changed_files} replacements≈{total_hits}")


if __name__ == "__main__":
    main()
