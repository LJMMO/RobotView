#ifndef _ROBOTTPSTRATEGY_PIPELINE_H_


#define _ROBOTTPSTRATEGY_PIPELINE_H_


#include "RobotExport.h"





#include "planning/RobotTpStrategyTypes.h"





#include "model/RobotSceneModel.h"





#include <TopoDS_Shape.hxx>





#include <QHash>





#include <memory>





class ROBOTTPSTRATEGY_API RobotTpStrategyBase


{


public:


    virtual ~RobotTpStrategyBase() = default;


    virtual QString name() const = 0;


    virtual RobotTpStrategyOperationType operationType() const = 0;


    virtual bool process(struct RobotTpStrategyPlanningContext& context, QString& errorMessage) const = 0;


};





struct ROBOTTPSTRATEGY_API RobotTpStrategyResolvedModel


{


    TopoDS_Shape shape;


    Pose6d modelPoseMm;


    RobotBoundingBox3d modelShapeBoundsMm;


    RobotTransform3d shapeToWorldSceneMm = RobotTransform3d::identity();


    bool hasShapeToWorldSceneMm = false;


};





struct ROBOTTPSTRATEGY_API RobotTpStrategyPlanningContext


{


    RobotTpStrategyEnvironment environment;


    RobotTpStrategyProcessRecipe recipe;


    std::vector<RobotTpStrategySelectedEntity> entities;


    QHash<QString, RobotTpStrategyResolvedModel> resolvedModels;


    RobotTpStrategySelectedEntity entity;


    TopoDS_Shape shape;


    Pose6d modelPoseMm;


    RobotBoundingBox3d modelShapeBoundsMm;


    RobotTransform3d shapeToWorldSceneMm = RobotTransform3d::identity();


    bool hasShapeToWorldSceneMm = false;


    bool hasShape = false;





    std::vector<RobotTpStrategyPathPoint> pathPoints;


    std::vector<Pose6d> approachPosesMm;


    std::vector<Pose6d> machiningPosesMm;


    std::vector<Pose6d> retractPosesMm;


    std::vector<Pose6d> previewPosesMm;


    RobotTpPreviewDisplayOptions previewDisplay;





    /// 当前正在执行的节点参数（NodeWidget key，已去掉 (mm)/(°)）。


    QJsonObject nodeParams;





    double discretizeStepMm = 5.0;


    double faceStepMm = 10.0;


    double approachOffsetMm = 30.0;


    double retractOffsetMm = 30.0;


    double postureRotationDeg = 0.0;


};





class ROBOTTPSTRATEGY_API RobotTpStrategyPipeline


{


public:


    RobotTpStrategyPlanningResult execute(


        const RobotTpStrategyProcessRecipe& recipe,


        const std::vector<RobotTpStrategySelectedEntity>& entities,


        const RobotTpStrategyEnvironment& environment,


        bool includeCreateNodes,


        const std::vector<std::vector<RobotTpStrategyPathPoint>>* cachedPathPointGroups = nullptr) const;





private:


    bool executeNode(


        const RobotTpStrategyNodeSummary& node,


        RobotTpStrategyPlanningContext& context,


        QString& errorMessage) const;


};





#endif // _ROBOTTPSTRATEGY_PIPELINE_H_


