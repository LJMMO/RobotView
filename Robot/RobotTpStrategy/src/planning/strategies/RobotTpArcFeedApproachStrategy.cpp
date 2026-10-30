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



class RobotTpArcFeedApproachStrategy : public RobotTpStrategyBase

{

public:

    QString name() const override { return QStringLiteral("圆弧进刀工艺策略"); }

    RobotTpStrategyOperationType operationType() const override

    {

        return RobotTpStrategyOperationType::Processing;

    }



    bool process(RobotTpStrategyPlanningContext& context, QString& errorMessage) const override

    {

        if (!robotTpStrategy::requirePath(context, errorMessage, QStringLiteral("圆弧进刀")))

        {

            return false;

        }



        const RobotTpStrategyPathPoint& first = context.pathPoints.front();

        const double d1x = robotTpStrategy::ctxDouble(

            context, {QStringLiteral("进刀点1X方向进刀距离(沿加工起始点物体系)")}, 0.0);

        const double d1y = robotTpStrategy::ctxDouble(

            context, {QStringLiteral("进刀点1Y方向进刀距离(沿加工起始点物体系)")}, 0.0);

        const double d1z = robotTpStrategy::ctxDouble(

            context, {QStringLiteral("进刀点1Z方向进刀距离(沿加工起始点物体系)")}, 0.0);

        const double d2x = robotTpStrategy::ctxDouble(

            context, {QStringLiteral("进刀点2X方向进刀距离(沿进刀点1物体系)")}, 0.0);

        const double d2y = robotTpStrategy::ctxDouble(

            context, {QStringLiteral("进刀点2Y方向进刀距离(沿进刀点1物体系)")}, 0.0);

        const double d2z = robotTpStrategy::ctxDouble(

            context, {QStringLiteral("进刀点2Z方向进刀距离(沿进刀点1物体系)")}, 0.0);

        const int arcCount = std::max(2, robotTpStrategy::ctxInt(context, {QStringLiteral("圆弧离散线段数")}, 10));



        const gp_Pnt approach1 = first.shapePointMm.Translated(

            robotTpStrategy::offsetAlongTool(first.shapeTangent, first.shapeNormal, d1x, d1y, d1z));

        const gp_Pnt approach2 = approach1.Translated(

            robotTpStrategy::offsetAlongTool(first.shapeTangent, first.shapeNormal, d2x, d2y, d2z));



        context.approachPosesMm = {

            robotTpStrategy::poseFromShape(context, approach1, first.shapeTangent, first.shapeNormal),

            robotTpStrategy::poseFromShape(context, approach2, first.shapeTangent, first.shapeNormal)};



        const std::vector<gp_Pnt> arcPoints =

            robotTpStrategy::sampleArcInToolZPlane(approach2, first.shapePointMm, first.shapeNormal, arcCount);

        for (const gp_Pnt& arcPoint : arcPoints)

        {

            context.approachPosesMm.push_back(

                robotTpStrategy::poseFromShape(context, arcPoint, first.shapeTangent, first.shapeNormal));

        }

        return true;

    }

};



REGISTER_ROBOT_TP_STRATEGY(RobotTpArcFeedApproachStrategy);

