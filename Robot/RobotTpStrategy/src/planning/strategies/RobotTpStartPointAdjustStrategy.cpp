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

class RobotTpStartPointAdjustStrategy : public RobotTpStrategyBase
{
public:
    QString name() const override { return QStringLiteral("轨迹起点调整策略"); }
    RobotTpStrategyOperationType operationType() const override
    {
        return RobotTpStrategyOperationType::Processing;
    }

    bool process(RobotTpStrategyPlanningContext& context, QString& errorMessage) const override
    {
        if (!robotTpStrategy::requirePath(context, errorMessage, QStringLiteral("轨迹起点调整")))
        {
            return false;
        }

        int adjustPoints = robotTpStrategy::ctxInt(context, {QStringLiteral("起点后移点数")}, 0);
        if (adjustPoints <= 0)
        {
            return true;
        }

        const int originalSize = static_cast<int>(context.pathPoints.size());
        if (adjustPoints >= originalSize)
        {
            adjustPoints = originalSize - 1;
        }

        std::vector<RobotTpStrategyPathPoint> rotated;
        rotated.reserve(context.pathPoints.size());
        rotated.insert(
            rotated.end(),
            context.pathPoints.begin() + adjustPoints,
            context.pathPoints.end());

        const bool sameStart = robotTpStrategy::ctxBool(context, {QStringLiteral("起始点相同")}, false);
        if (sameStart)
        {
            const int copyCount = std::min(adjustPoints, originalSize - 1);
            rotated.insert(
                rotated.end(),
                context.pathPoints.begin() + 1,
                context.pathPoints.begin() + 1 + copyCount);
            if (static_cast<int>(rotated.size()) < originalSize)
            {
                rotated.insert(
                    rotated.end(),
                    context.pathPoints.begin(),
                    context.pathPoints.begin() + (originalSize - static_cast<int>(rotated.size())));
            }
            if (static_cast<int>(rotated.size()) > originalSize)
            {
                rotated.resize(static_cast<size_t>(originalSize));
            }
        }
        else
        {
            rotated.insert(
                rotated.end(),
                context.pathPoints.begin(),
                context.pathPoints.begin() + adjustPoints);
        }

        context.pathPoints = std::move(rotated);
        return true;
    }
};

REGISTER_ROBOT_TP_STRATEGY(RobotTpStartPointAdjustStrategy);
