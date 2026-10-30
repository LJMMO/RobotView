#ifndef _ROBOTOCC_FACE_DISCRETIZER_H_
#define _ROBOTOCC_FACE_DISCRETIZER_H_
#include "RobotExport.h"

#include "part/RobotOcctEdgeDiscretizer.h"

#include <TopoDS_Face.hxx>

#include <vector>

class ROBOTOCC_API RobotOcctFaceDiscretizer
{
public:
    static bool discretize(
        const TopoDS_Face& face,
        double stepLengthMm,
        std::vector<RobotOcctEdgeSample>& outSamples,
        std::string& errorMessage);

    /// 把连续曲面放进同一参数网格，按间距生成一条弓字型离散。
    static bool discretizeConnected(
        const std::vector<TopoDS_Face>& faces,
        double stepLengthMm,
        std::vector<RobotOcctEdgeSample>& outSamples,
        std::string& errorMessage);

    /// uCount、vCount 为两个方向的采样点数。
    static bool discretizeConnected(
        const std::vector<TopoDS_Face>& faces,
        int uCount,
        int vCount,
        bool zigzag,
        std::vector<RobotOcctEdgeSample>& outSamples,
        std::string& errorMessage);
};

#endif // _ROBOTOCC_FACE_DISCRETIZER_H_
