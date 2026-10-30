#ifndef _ROBOTOCC_CIRCULAR_CUT_H_
#define _ROBOTOCC_CIRCULAR_CUT_H_
#include "RobotExport.h"

#include <string>

class TopoDS_Shape;
class gp_Dir;
class gp_Pnt;

// 沿 axisIntoBody 方向用圆柱体从 center 做布尔差切除。
class ROBOTOCC_API RobotOcctCircularCut
{
public:
    static bool apply(
        TopoDS_Shape& inOutShape,
        const gp_Pnt& center,
        const gp_Dir& axisIntoBody,
        double radius,
        double depth,
        std::string& errorMessage);
};

#endif // _ROBOTOCC_CIRCULAR_CUT_H_
