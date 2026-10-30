#ifndef _ROBOTTPSTRATEGY_TYPES_H_


#define _ROBOTTPSTRATEGY_TYPES_H_


#include "RobotExport.h"





#include "core/RobotTransform3d.h"


#include "core/RobotTypes.h"





#include <QHash>


#include <QJsonObject>


#include <QString>





#include <gp_Dir.hxx>


#include <gp_Pnt.hxx>





#include <vector>





enum class RobotTpStrategyOperationType


{


    Discrete,


    Processing,


    PreDisplay,


    Create,


    Unknown


};





enum class RobotTpFeatureKind


{


    Edge,


    Face,


    ProjectionCurve


};





struct ROBOTTPSTRATEGY_API RobotTpStrategyNodeSummary


{


    int index = -1;


    QString name;


    QString displayName;


    RobotTpStrategyOperationType operationType = RobotTpStrategyOperationType::Unknown;


    QJsonObject params;


};





struct ROBOTTPSTRATEGY_API RobotTpStrategyProcessRecipe


{


    QString processName;


    QString sourcePath;


    std::vector<RobotTpStrategyNodeSummary> nodes;


    bool valid = false;


};





struct ROBOTTPSTRATEGY_API RobotTpStrategySelectedEntity


{


    QString dataObjectId;


    QString displayName;


    RobotTpFeatureKind featureKind = RobotTpFeatureKind::Edge;


    int primaryIndex = 1;


    int secondaryIndex = 1;


    /// 连通边链（1-based 边索引，有序）。非空时按 Wire 离散；否则仅用 primaryIndex。


    std::vector<int> edgeChainIndices;


};





struct ROBOTTPSTRATEGY_API RobotTpStrategyPathPoint


{


    gp_Pnt shapePointMm;


    gp_Dir shapeTangent;


    gp_Dir shapeNormal;


    Pose6d worldPoseMm;


    Pose6d robotPoseMm;


    bool hasPose = false;


    /// 路径点所属场景模型（多选特征合并管道时用于坐标变换）。


    QString sourceDataObjectId;


};





struct ROBOTTPSTRATEGY_API RobotTpStrategyEnvironment


{


    const class RobotOcctSolidStore* solidStore = nullptr;


    class RobotDataManager* dataManager = nullptr;


    RobotTransform3d worldToRobotBase = RobotTransform3d::identity();


    bool hasActiveArm = false;


    /// 场景模型当前的形状坐标(mm)到世界场景(mm)矩阵，含用户移动后的位姿和内容居中偏移。


    QHash<QString, RobotTransform3d> shapeToWorldSceneMmByModelId;


};





struct ROBOTTPSTRATEGY_API RobotTpPreviewDisplayOptions


{


    bool showAxisX = true;


    bool showAxisY = true;


    bool showAxisZ = true;


    bool showPathLines = true;


};





struct ROBOTTPSTRATEGY_API RobotTpStrategyPlanningResult


{


    bool success = false;


    QString message;


    std::vector<Pose6d> previewPosesMm;


    RobotTpPreviewDisplayOptions previewDisplay;


    std::vector<Pose6d> machiningPosesMm;


    std::vector<Pose6d> approachPosesMm;


    std::vector<Pose6d> retractPosesMm;


    /// 每个连通特征组的路径点。预览成功后确认可只重跑创建节点。


    std::vector<std::vector<RobotTpStrategyPathPoint>> pathPointGroups;


};





ROBOTTPSTRATEGY_API QString robotTpStrategyOperationTypeLabel(RobotTpStrategyOperationType type);





#endif // _ROBOTTPSTRATEGY_TYPES_H_


