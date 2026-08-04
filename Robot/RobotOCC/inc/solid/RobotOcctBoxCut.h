#ifndef _ROBOTOCC_BOX_CUT_H_
#define _ROBOTOCC_BOX_CUT_H_
#include "RobotExport.h"

#include <string>

class TopoDS_Shape;
class gp_Dir;
class gp_Pnt;

// 沿 axisIntoBody 方向用方柱体从 center 做布尔差切除（正方形截面）。
class ROBOTOCC_API RobotOcctBoxCut
{
public:
    static bool apply(
        TopoDS_Shape& inOutShape,
        const gp_Pnt& center,
        const gp_Dir& axisIntoBody,
        double width,
        double depth,
        std::string& errorMessage);
};

#endif // _ROBOTOCC_BOX_CUT_H_
