#ifndef _ROBOTOCC_EDGE_PICKER_H_
#define _ROBOTOCC_EDGE_PICKER_H_
#include "RobotExport.h"

#include <TopoDS_Edge.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Pnt.hxx>

class ROBOTOCC_API RobotOcctEdgePicker
{
public:
    static int edgeCount(const TopoDS_Shape& shape);
    static TopoDS_Edge edgeByIndex(const TopoDS_Shape& shape, int oneBasedIndex);

    // 在 shape 坐标系中，选取距 shapePoint 最近且在 maxDistance 内的边（1-based 索引）。
    static int pickEdgeNearPoint(
        const TopoDS_Shape& shape,
        const gp_Pnt& shapePoint,
        double maxDistance);
};

#endif // _ROBOTOCC_EDGE_PICKER_H_
