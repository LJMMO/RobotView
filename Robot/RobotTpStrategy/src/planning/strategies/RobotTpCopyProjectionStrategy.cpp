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

class RobotTpCopyProjectionStrategy : public RobotTpStrategyBase
{
public:
    QString name() const override { return QStringLiteral("复制投影策略"); }
    RobotTpStrategyOperationType operationType() const override
    {
        return RobotTpStrategyOperationType::Processing;
    }

    bool process(RobotTpStrategyPlanningContext& context, QString& errorMessage) const override
    {
        if (!robotTpStrategy::applyCopy(
                context,
                errorMessage,
                robotTpStrategy::ctxString(context, {QStringLiteral("复制方式")}, QStringLiteral("物体系")),
                robotTpStrategy::ctxString(context, {QStringLiteral("复制方向")}, QStringLiteral("无")),
                robotTpStrategy::ctxInt(context, {QStringLiteral("复制次数")}, 0),
                robotTpStrategy::ctxDouble(context, {QStringLiteral("复制距离")}, 0.0),
                robotTpStrategy::ctxBool(context, {QStringLiteral("复制反转")}, false)))
        {
            return false;
        }

        if (!robotTpStrategy::ctxBool(context, {QStringLiteral("投影")}, false))
        {
            return true;
        }

        const bool preservePosture = robotTpStrategy::ctxBool(context, {QStringLiteral("保持原始姿态")}, true);
        robotTpStrategy::projectPathOntoEntityFace(context, preservePosture);
        return true;
    }
};

REGISTER_ROBOT_TP_STRATEGY(RobotTpCopyProjectionStrategy);
