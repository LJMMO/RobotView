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

class RobotTpFixedPostureStrategy : public RobotTpStrategyBase
{
public:
    QString name() const override { return QStringLiteral("固定加工姿态策略"); }
    RobotTpStrategyOperationType operationType() const override
    {
        return RobotTpStrategyOperationType::Processing;
    }

    bool process(RobotTpStrategyPlanningContext& context, QString& errorMessage) const override
    {
        if (!robotTpStrategy::ctxBool(context, {QStringLiteral("加工姿态固定")}, false))
        {
            return true;
        }
        if (!robotTpStrategy::requirePath(context, errorMessage, QStringLiteral("固定加工姿态")))
        {
            return false;
        }

        const gp_Dir tangent = context.pathPoints.front().shapeTangent;
        const gp_Dir normal = context.pathPoints.front().shapeNormal;
        for (RobotTpStrategyPathPoint& point : context.pathPoints)
        {
            point.shapeTangent = tangent;
            point.shapeNormal = normal;
            point.hasPose = false;
        }
        return true;
    }
};

REGISTER_ROBOT_TP_STRATEGY(RobotTpFixedPostureStrategy);
