#include "part/RobotOcctModelingTypes.h"

std::string robotOcctFeatureKindLabel(RobotOcctFeatureKind kind)
{
    switch (kind)
    {
    case RobotOcctFeatureKind::ImportBase:
        return "导入基体";
    case RobotOcctFeatureKind::Sketch:
        return "草图";
    case RobotOcctFeatureKind::ExtrudeBoss:
        return "拉伸凸台";
    case RobotOcctFeatureKind::ExtrudeCut:
        return "拉伸切除";
    case RobotOcctFeatureKind::RevolveBoss:
        return "旋转凸台";
    case RobotOcctFeatureKind::RevolveCut:
        return "旋转切除";
    case RobotOcctFeatureKind::Fillet:
        return "倒圆角";
    case RobotOcctFeatureKind::Chamfer:
        return "倒角";
    default:
        return "特征";
    }
}
