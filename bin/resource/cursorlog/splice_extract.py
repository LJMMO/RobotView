# -*- coding: utf-8 -*-
from pathlib import Path

path = Path(r"E:\Robot\Robot\RobotPcl\src\planning\RobotFeatureSurfaceFitter.cpp")
text = path.read_text(encoding="utf-8-sig")
newline = "\r\n" if "\r\n" in text else "\n"

text = text.replace('#include <pcl/search/kdtree.h>\n', '')
text = text.replace('#include <pcl/search/kdtree.h>\r\n', '')

if "#include <cstdint>" not in text:
    text = text.replace(
        "#include <algorithm>",
        "#include <algorithm>\n#include <cstdint>",
        1,
    )
if "#include <unordered_map>" not in text:
    text = text.replace(
        "#include <map>",
        "#include <map>\n#include <unordered_map>",
        1,
    )

helpers = r'''
struct CellKey
{
    std::int64_t x = 0;
    std::int64_t y = 0;
    std::int64_t z = 0;

    bool operator==(const CellKey& other) const
    {
        return x == other.x && y == other.y && z == other.z;
    }
};

struct CellKeyHash
{
    std::size_t operator()(const CellKey& key) const
    {
        std::size_t hash = static_cast<std::size_t>(key.x) * 73856093u;
        hash ^= static_cast<std::size_t>(key.y) * 19349663u;
        hash ^= static_cast<std::size_t>(key.z) * 83492791u;
        return hash;
    }
};

CellKey cellKeyOf(double x, double y, double z, double cellSize)
{
    return {
        static_cast<std::int64_t>(std::floor(x / cellSize)),
        static_cast<std::int64_t>(std::floor(y / cellSize)),
        static_cast<std::int64_t>(std::floor(z / cellSize))};
}
'''

marker = "bool nearAnyFeatureXy("
index = text.find(marker)
if index < 0:
    raise SystemExit("nearAnyFeatureXy not found")
text = text[:index] + helpers + "\n" + text[index:]

start = text.find("RobotFeatureSurfaceFitResult RobotFeatureSurfaceFitter::extract(")
end = text.find("RobotFeatureSurfaceFitResult RobotFeatureSurfaceFitter::fit(")
if start < 0 or end < 0 or end <= start:
    raise SystemExit(f"markers missing {start} {end}")

new_extract = Path(r"E:\Robot\bin\resource\cursorlog\feature_extract_new.cpp").read_text(encoding="utf-8")
text = text[:start] + new_extract.strip() + "\n\n" + text[end:]
text = text.replace("\r\n", "\n").replace("\n", newline)
if not text.startswith("\ufeff"):
    text = "\ufeff" + text
path.write_text(text, encoding="utf-8")
print("spliced", path, "chars", len(text))
