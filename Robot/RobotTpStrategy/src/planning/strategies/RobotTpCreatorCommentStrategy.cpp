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

class RobotTpCreatorCommentStrategy : public RobotTpStrategyBase
{
public:
    QString name() const override { return QStringLiteral("注释指令创建策略"); }
    RobotTpStrategyOperationType operationType() const override
    {
        return RobotTpStrategyOperationType::Create;
    }

    bool process(RobotTpStrategyPlanningContext& context, QString& errorMessage) const override
    {
        Q_UNUSED(context);
        Q_UNUSED(errorMessage);
        return true;
    }
};

REGISTER_ROBOT_TP_STRATEGY(RobotTpCreatorCommentStrategy);
