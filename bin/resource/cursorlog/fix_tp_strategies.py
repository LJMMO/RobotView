import re
from pathlib import Path

p = Path(r'E:\Robot\Robot\RobotTpStrategy\src\planning\RobotTpStrategyHelpers.cpp')
text = p.read_text(encoding='utf-8')
text = text.replace('namespace\n{', 'namespace robotTpStrategy\n{', 1)
p.write_text(text, encoding='utf-8')

strat_dir = Path(r'E:\Robot\Robot\RobotTpStrategy\src\planning\strategies')
names = [
    'ctxDouble', 'ctxInt', 'ctxBool', 'ctxString', 'requirePath', 'resolveIndexRange',
    'applyCopy', 'projectPathOntoEntityFace', 'poseFromShape', 'offsetPoseAlongToolZ',
    'sampleArcInToolZPlane', 'maybeReverseByFeed', 'ensurePathPoses', 'reversePath',
    'rotateDir', 'toolAxisX', 'toolAxisY', 'toolAxisZ', 'offsetAlongTool',
    'worldAxisOffset', 'toolAxisOffset',
]

common = (
    '#include "planning/RobotTpStrategyHelpers.h"\n'
    '#include "planning/RobotTpStrategyRegistry.h"\n\n'
    '#include "part/RobotOcctEdgeDiscretizer.h"\n'
    '#include "part/RobotOcctEdgePicker.h"\n'
    '#include "part/RobotOcctFaceDiscretizer.h"\n'
    '#include "part/RobotOcctFacePicker.h"\n\n'
    '#include <BRepAdaptor_Surface.hxx>\n'
    '#include <BRepClass_FaceClassifier.hxx>\n'
    '#include <BRepTools.hxx>\n'
    '#include <BRep_Tool.hxx>\n'
    '#include <GeomAPI_ProjectPointOnSurf.hxx>\n'
    '#include <Geom_Surface.hxx>\n'
    '#include <Precision.hxx>\n'
    '#include <TopAbs.hxx>\n'
    '#include <TopoDS_Edge.hxx>\n'
    '#include <TopoDS_Face.hxx>\n'
    '#include <gp_Pnt2d.hxx>\n'
    '#include <gp_Trsf.hxx>\n'
    '#include <gp_Vec2d.hxx>\n'
    '#include <gp_XY.hxx>\n\n'
)

for f in strat_dir.glob('*.cpp'):
    body = f.read_text(encoding='utf-8')
    body = re.sub(r'^#include[\s\S]*?(?=^class RobotTp)', '', body, flags=re.M)
    for n in names:
        body = re.sub(r'(?<!::)\b' + n + r'\(', 'robotTpStrategy::' + n + '(', body)
    f.write_text(common + body, encoding='utf-8')

print('updated', len(list(strat_dir.glob('*.cpp'))), 'strategies')
