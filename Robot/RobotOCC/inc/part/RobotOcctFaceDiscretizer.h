#ifndef _ROBOTOCC_FACE_DISCRETIZER_H_
#define _ROBOTOCC_FACE_DISCRETIZER_H_
#include "RobotExport.h"

#include "part/RobotOcctEdgeDiscretizer.h"

#include <TopoDS_Face.hxx>

class ROBOTOCC_API RobotOcctFaceDiscretizer
{
public:
    static bool discretize(
        const TopoDS_Face& face,
        double stepLengthMm,
        std::vector<RobotOcctEdgeSample>& outSamples,
        std::string& errorMessage);
};

#endif // _ROBOTOCC_FACE_DISCRETIZER_H_
