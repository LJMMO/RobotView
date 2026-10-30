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





class RobotTpPreviewStrategy : public RobotTpStrategyBase


{


public:


    QString name() const override { return QStringLiteral("通用预显示策略"); }


    RobotTpStrategyOperationType operationType() const override


    {


        return RobotTpStrategyOperationType::PreDisplay;


    }





    bool process(RobotTpStrategyPlanningContext& context, QString& errorMessage) const override


    {


        robotTpStrategy::ensurePathPoses(context);


        context.previewDisplay.showAxisX = robotTpStrategy::ctxBool(


            context, {QStringLiteral("显示X轴")}, true);


        context.previewDisplay.showAxisY = robotTpStrategy::ctxBool(


            context, {QStringLiteral("显示Y轴")}, true);


        context.previewDisplay.showAxisZ = robotTpStrategy::ctxBool(


            context, {QStringLiteral("显示Z轴")}, true);


        context.previewDisplay.showPathLines = robotTpStrategy::ctxBool(


            context, {QStringLiteral("显示轨迹连线")}, true);


        context.previewPosesMm.clear();


        context.previewPosesMm.insert(


            context.previewPosesMm.end(),


            context.approachPosesMm.begin(),


            context.approachPosesMm.end());


        for (const RobotTpStrategyPathPoint& point : context.pathPoints)


        {


            if (point.hasPose)


            {


                context.previewPosesMm.push_back(point.worldPoseMm);


            }


        }


        context.previewPosesMm.insert(


            context.previewPosesMm.end(),


            context.retractPosesMm.begin(),


            context.retractPosesMm.end());





        if (context.previewPosesMm.empty())


        {


            errorMessage = QStringLiteral("预览无有效位姿");


            return false;


        }


        return true;


    }


};





REGISTER_ROBOT_TP_STRATEGY(RobotTpPreviewStrategy);


