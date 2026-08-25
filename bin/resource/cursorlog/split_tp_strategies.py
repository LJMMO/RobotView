import re
from pathlib import Path

src_path = Path(r'E:\Robot\Robot\RobotTpStrategy\src\planning\RobotTpStrategyFactory.cpp')
src = src_path.read_text(encoding='utf-8')

m = re.search(r'namespace\s*\{(.*?)^class RobotTp', src, re.S | re.M)
helpers = m.group(1) if m else ''

blocks = []
for match in re.finditer(r'^class (RobotTp\w+) : public RobotTpStrategyBase', src, re.M):
    blocks.append((match.group(1), match.start()))

blocks_with_end = []
for i, (name, start) in enumerate(blocks):
    end = blocks[i + 1][1] if i + 1 < len(blocks) else src.find('} // namespace\n\nstd::unique_ptr')
    blocks_with_end.append((name, src[start:end].rstrip()))

out_dir = Path(r'E:\Robot\Robot\RobotTpStrategy\src\planning\strategies')
out_dir.mkdir(parents=True, exist_ok=True)

common_header = '''#include "planning/RobotTpStrategyHelpers.h"
#include "planning/RobotTpStrategyRegistry.h"

#include <Precision.hxx>

'''

for name, body in blocks_with_end:
    if name == 'RobotTpPassThroughProcessingStrategy':
        continue
    content = common_header + body + '\n\nREGISTER_ROBOT_TP_STRATEGY(' + name + ');\n'
    (out_dir / f'{name}.cpp').write_text(content, encoding='utf-8')
    print('wrote', name)

helpers_cpp_prefix = '''#include "planning/RobotTpStrategyHelpers.h"

#include "part/RobotOcctEdgePicker.h"
#include "part/RobotOcctFacePicker.h"
#include "planning/RobotTpStrategyCoordinates.h"

#include <BRepAdaptor_Surface.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <BRepTools.hxx>
#include <BRep_Tool.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <Geom_Surface.hxx>
#include <Precision.hxx>
#include <TopAbs.hxx>
#include <gp_Ax1.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec2d.hxx>
#include <gp_XY.hxx>

#include <QJsonObject>
#include <algorithm>
#include <cmath>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace
{
'''
Path(r'E:\Robot\Robot\RobotTpStrategy\src\planning\RobotTpStrategyHelpers.cpp').write_text(
    helpers_cpp_prefix + helpers + '}\n', encoding='utf-8')
print('helpers lines', len(helpers.splitlines()))
print('strategy count', sum(1 for n, _ in blocks_with_end if n != 'RobotTpPassThroughProcessingStrategy'))
