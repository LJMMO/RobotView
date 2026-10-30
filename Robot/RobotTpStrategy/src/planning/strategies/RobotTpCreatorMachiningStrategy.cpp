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





class RobotTpCreatorMachiningStrategy : public RobotTpStrategyBase


{


public:


    QString name() const override { return QStringLiteral("加工指令创建策略"); }


    RobotTpStrategyOperationType operationType() const override


    {


        return RobotTpStrategyOperationType::Create;


    }





    bool process(RobotTpStrategyPlanningContext& context, QString& errorMessage) const override


    {


        if (!robotTpStrategy::requirePath(context, errorMessage, QStringLiteral("创建加工指令")))


        {


            return false;


        }


        robotTpStrategy::ensurePathPoses(context);


        context.machiningPosesMm.clear();


        for (const RobotTpStrategyPathPoint& point : context.pathPoints)


        {


            context.machiningPosesMm.push_back(


                context.environment.hasActiveArm ? point.robotPoseMm : point.worldPoseMm);


        }


        if (context.machiningPosesMm.empty())


        {


            errorMessage = QStringLiteral("无法创建加工点");


            return false;


        }


        return true;


    }


};





REGISTER_ROBOT_TP_STRATEGY(RobotTpCreatorMachiningStrategy);


