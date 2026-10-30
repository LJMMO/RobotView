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



class RobotTpArcRetractionStrategy : public RobotTpStrategyBase

{

public:

    QString name() const override { return QStringLiteral("圆弧退刀工艺策略"); }

    RobotTpStrategyOperationType operationType() const override

    {

        return RobotTpStrategyOperationType::Processing;

    }



    bool process(RobotTpStrategyPlanningContext& context, QString& errorMessage) const override

    {

        if (!robotTpStrategy::requirePath(context, errorMessage, QStringLiteral("圆弧退刀")))

        {

            return false;

        }



        const RobotTpStrategyPathPoint& last = context.pathPoints.back();

        const double d1x = robotTpStrategy::ctxDouble(

            context, {QStringLiteral("退刀点1X方向退刀距离(沿加工终止点物体系)")}, 0.0);

        const double d1y = robotTpStrategy::ctxDouble(

            context, {QStringLiteral("退刀点1Y方向退刀距离(沿加工终止点物体系)")}, 0.0);

        const double d1z = robotTpStrategy::ctxDouble(

            context, {QStringLiteral("退刀点1Z方向退刀距离(沿加工终止点物体系)")}, 0.0);

        const double d2x = robotTpStrategy::ctxDouble(

            context, {QStringLiteral("退刀点2X方向退刀距离(沿退刀点1物体系)")}, 0.0);

        const double d2y = robotTpStrategy::ctxDouble(

            context, {QStringLiteral("退刀点2Y方向退刀距离(沿退刀点1物体系)")}, 0.0);

        const double d2z = robotTpStrategy::ctxDouble(

            context, {QStringLiteral("退刀点2Z方向退刀距离(沿退刀点1物体系)")}, 0.0);

        const int arcCount = std::max(2, robotTpStrategy::ctxInt(context, {QStringLiteral("圆弧离散线段数")}, 10));



        const gp_Pnt retract1 = last.shapePointMm.Translated(

            robotTpStrategy::offsetAlongTool(last.shapeTangent, last.shapeNormal, d1x, d1y, d1z));

        const gp_Pnt retract2 = retract1.Translated(

            robotTpStrategy::offsetAlongTool(last.shapeTangent, last.shapeNormal, d2x, d2y, d2z));



        context.retractPosesMm.clear();

        const std::vector<gp_Pnt> arcPoints =

            robotTpStrategy::sampleArcInToolZPlane(last.shapePointMm, retract1, last.shapeNormal, arcCount);

        for (const gp_Pnt& arcPoint : arcPoints)

        {

            context.retractPosesMm.push_back(

                robotTpStrategy::poseFromShape(context, arcPoint, last.shapeTangent, last.shapeNormal));

        }

        context.retractPosesMm.push_back(

            robotTpStrategy::poseFromShape(context, retract1, last.shapeTangent, last.shapeNormal));

        context.retractPosesMm.push_back(

            robotTpStrategy::poseFromShape(context, retract2, last.shapeTangent, last.shapeNormal));

        return true;

    }

};



REGISTER_ROBOT_TP_STRATEGY(RobotTpArcRetractionStrategy);

