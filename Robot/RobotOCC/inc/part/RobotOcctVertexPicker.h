#ifndef _ROBOTOCC_VERTEX_PICKER_H_
#define _ROBOTOCC_VERTEX_PICKER_H_
#include "RobotExport.h"

#include <TopoDS_Shape.hxx>
#include <gp_Pnt.hxx>

class ROBOTOCC_API RobotOcctVertexPicker
{
public:
    static int vertexCount(const TopoDS_Shape& shape);
    static gp_Pnt vertexPointByIndex(const TopoDS_Shape& shape, int oneBasedIndex);

    // 在 shape 坐标系中，选取距 shapePoint 最近且在 maxDistance 内的顶点（1-based 索引）。
    static int pickVertexNearPoint(
        const TopoDS_Shape& shape,
        const gp_Pnt& shapePoint,
        double maxDistance);
};

#endif // _ROBOTOCC_VERTEX_PICKER_H_
