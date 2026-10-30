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

class RobotTpPostureReversalStrategy : public RobotTpStrategyBase
{
public:
    QString name() const override { return QStringLiteral("反向变换策略"); }
    RobotTpStrategyOperationType operationType() const override
    {
        return RobotTpStrategyOperationType::Processing;
    }

    bool process(RobotTpStrategyPlanningContext& context, QString& errorMessage) const override
    {
        const QString axis = robotTpStrategy::ctxString(context, {QStringLiteral("反向坐标轴")}, QStringLiteral("无"));
        if (axis == QStringLiteral("无"))
        {
            return true;
        }
        if (!robotTpStrategy::requirePath(context, errorMessage, QStringLiteral("反向变换")))
        {
            return false;
        }

        for (RobotTpStrategyPathPoint& point : context.pathPoints)
        {
            if (axis == QStringLiteral("X"))
            {
                point.shapeTangent.Reverse();
            }
            else if (axis == QStringLiteral("Z"))
            {
                point.shapeNormal.Reverse();
            }
            else if (axis == QStringLiteral("Y"))
            {
                point.shapeTangent.Reverse();
                point.shapeNormal.Reverse();
            }
            point.hasPose = false;
        }
        return true;
    }
};

REGISTER_ROBOT_TP_STRATEGY(RobotTpPostureReversalStrategy);
