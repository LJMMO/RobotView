#include "planning/RobotTpStrategyHelpers.h"
#include "planning/RobotTpStrategyRegistry.h"

#include "part/RobotOcctEdgeDiscretizer.h"
#include "part/RobotOcctEdgePicker.h"
#include "part/RobotOcctFaceDiscretizer.h"
#include "part/RobotOcctFacePicker.h"

#include <BRepAdaptor_Surface.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <BRepTools.hxx>
#include <BRep_Tool.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <Geom_Surface.hxx>
#include <Precision.hxx>
#include <TopAbs.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Pnt2d.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec2d.hxx>
#include <gp_XY.hxx>

class RobotTpPointCuttingStrategy : public RobotTpStrategyBase
{
public:
    QString name() const override { return QStringLiteral("轨迹裁剪策略"); }
    RobotTpStrategyOperationType operationType() const override
    {
        return RobotTpStrategyOperationType::Processing;
    }

    bool process(RobotTpStrategyPlanningContext& context, QString& errorMessage) const override
    {
        if (!robotTpStrategy::requirePath(context, errorMessage, QStringLiteral("轨迹裁剪")))
        {
            return false;
        }

        const int skipHead = std::max(0, robotTpStrategy::ctxInt(context, {QStringLiteral("起点后移点数")}, 0));
        const int skipTail = std::max(0, robotTpStrategy::ctxInt(context, {QStringLiteral("终点前移点数")}, 0));
        if (skipHead == 0 && skipTail == 0)
        {
            return true;
        }

        const int originalSize = static_cast<int>(context.pathPoints.size());
        int head = std::min(skipHead, originalSize - 1);
        int tail = std::min(skipTail, originalSize - 1 - head);
        const int newSize = originalSize - head - tail;
        if (newSize < 1)
        {
            errorMessage = QStringLiteral("轨迹裁剪后无剩余点");
            return false;
        }

        context.pathPoints.assign(
            context.pathPoints.begin() + head,
            context.pathPoints.begin() + head + newSize);
        return true;
    }
};

REGISTER_ROBOT_TP_STRATEGY(RobotTpPointCuttingStrategy);
