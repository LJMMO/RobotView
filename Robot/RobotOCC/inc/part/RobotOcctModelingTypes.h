#ifndef _ROBOTOCC_MODELING_TYPES_H_
#define _ROBOTOCC_MODELING_TYPES_H_
#include "RobotExport.h"

#include <string>

enum class RobotOcctFeatureKind
{
    ImportBase = 0,
    Sketch,
    ExtrudeBoss,
    ExtrudeCut,
    RevolveBoss,
    RevolveCut,
    Fillet,
    Chamfer
};

enum class RobotOcctSketchPlaneKind
{
    StandardFront = 0,
    StandardTop,
    StandardRight,
    FaceReference,
    ThreePoint,
    LineAndAngle
};

enum class RobotOcctSketchEntityKind
{
    Line = 0,
    Circle,
    Arc,
    Rectangle
};

enum class RobotOcctExtrudeDirection
{
    OneSide = 0,
    Reverse,
    MidPlane
};

std::string robotOcctFeatureKindLabel(RobotOcctFeatureKind kind);

#endif // _ROBOTOCC_MODELING_TYPES_H_
