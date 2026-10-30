#ifndef _ROBOTOCC_GEODESIC_FACE_DISCRETIZER_H_
#define _ROBOTOCC_GEODESIC_FACE_DISCRETIZER_H_
#include "RobotExport.h"

#include "part/RobotOcctEdgeDiscretizer.h"

#include <TopoDS_Face.hxx>

#include <string>
#include <vector>

/// 等测地线面离散：到外边界一条源曲线的曲面距离每隔 stepLengthMm 取一条等值线。
class ROBOTOCC_API RobotOcctGeodesicFaceDiscretizer
{
public:
    static bool discretize(
        const TopoDS_Face& face,
        double spacingMm,
        double sampleSpacingMm,
        bool zigzag,
        std::vector<RobotOcctEdgeSample>& outSamples,
        std::string& errorMessage);

    /// 连续曲面共用一个测地距离场，等值线可以跨过共边。
    static bool discretize(
        const std::vector<TopoDS_Face>& faces,
        double spacingMm,
        double sampleSpacingMm,
        bool zigzag,
        std::vector<RobotOcctEdgeSample>& outSamples,
        std::string& errorMessage);
};

#endif // _ROBOTOCC_GEODESIC_FACE_DISCRETIZER_H_
