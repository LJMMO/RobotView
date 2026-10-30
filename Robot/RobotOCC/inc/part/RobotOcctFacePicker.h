#ifndef _ROBOTOCC_FACE_PICKER_H_
#define _ROBOTOCC_FACE_PICKER_H_
#include "RobotExport.h"

#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Pnt.hxx>

class ROBOTOCC_API RobotOcctFacePicker
{
public:
    static int faceCount(const TopoDS_Shape& shape);
    static TopoDS_Face faceByIndex(const TopoDS_Shape& shape, int oneBasedIndex);

    static int pickFaceNearPoint(
        const TopoDS_Shape& shape,
        const gp_Pnt& shapePoint,
        double maxDistance);
};

#endif // _ROBOTOCC_FACE_PICKER_H_
