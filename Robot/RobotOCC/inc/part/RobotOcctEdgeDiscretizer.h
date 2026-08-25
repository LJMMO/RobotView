#ifndef _ROBOTOCC_EDGE_DISCRETIZER_H_
#define _ROBOTOCC_EDGE_DISCRETIZER_H_
#include "RobotExport.h"

#include <TopoDS_Edge.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>

#include <vector>

struct ROBOTOCC_API RobotOcctEdgeSample
{
    gp_Pnt point;
    gp_Dir tangent;
};

/// 沿 TopoDS_Edge 均匀弧长采样（shape 坐标系，单位与 CAD 一致，通常为 mm）。
class ROBOTOCC_API RobotOcctEdgeDiscretizer
{
public:
    /// stepLength：相邻采样点目标弧长（mm）。<=0 时使用 5.0。
    static bool discretize(
        const TopoDS_Edge& edge,
        double stepLength,
        std::vector<RobotOcctEdgeSample>& outSamples,
        std::string& errorMessage);

    /// 沿 Wire（可含多段边）均匀弧长采样。
    static bool discretizeWire(
        const TopoDS_Wire& wire,
        double stepLength,
        std::vector<RobotOcctEdgeSample>& outSamples,
        std::string& errorMessage);
};

#endif // _ROBOTOCC_EDGE_DISCRETIZER_H_
