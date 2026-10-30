#include "planning/RobotTpStrategyPipeline.h"





#include "planning/RobotTpStrategyFactory.h"


#include "planning/RobotTpStrategyHelpers.h"





namespace


{


void appendContextResult(


    const RobotTpStrategyPlanningContext& context,


    RobotTpStrategyPlanningResult& result)


{


    result.previewPosesMm.insert(


        result.previewPosesMm.end(),


        context.previewPosesMm.begin(),


        context.previewPosesMm.end());


    result.approachPosesMm.insert(


        result.approachPosesMm.end(),


        context.approachPosesMm.begin(),


        context.approachPosesMm.end());


    result.machiningPosesMm.insert(


        result.machiningPosesMm.end(),


        context.machiningPosesMm.begin(),


        context.machiningPosesMm.end());


    result.retractPosesMm.insert(


        result.retractPosesMm.end(),


        context.retractPosesMm.begin(),


        context.retractPosesMm.end());


    result.previewDisplay = context.previewDisplay;


    result.pathPointGroups.push_back(context.pathPoints);


}


} // namespace





bool RobotTpStrategyPipeline::executeNode(


    const RobotTpStrategyNodeSummary& node,


    RobotTpStrategyPlanningContext& context,


    QString& errorMessage) const


{


    robotTpApplyNodeParams(context, node);


    const std::unique_ptr<RobotTpStrategyBase> strategy =


        robotTpCreateStrategyByName(node.displayName.isEmpty() ? node.name : node.displayName);


    if (!strategy)


    {


        errorMessage = QStringLiteral("未知策略: %1").arg(node.name);


        return false;


    }


    return strategy->process(context, errorMessage);


}





RobotTpStrategyPlanningResult RobotTpStrategyPipeline::execute(


    const RobotTpStrategyProcessRecipe& recipe,


    const std::vector<RobotTpStrategySelectedEntity>& entities,


    const RobotTpStrategyEnvironment& environment,


    bool includeCreateNodes,


    const std::vector<std::vector<RobotTpStrategyPathPoint>>* cachedPathPointGroups) const


{


    RobotTpStrategyPlanningResult result;


    if (!recipe.valid)


    {


        result.message = QStringLiteral("工艺配方无效");


        return result;


    }


    if (entities.empty())


    {


        result.message = QStringLiteral("请至少选择一个 CAD 特征");


        return result;


    }





    QString groupError;


    const std::vector<std::vector<RobotTpStrategySelectedEntity>> entityGroups =


        robotTpStrategy::groupEntitiesForPipelineExecution(entities, environment, groupError);


    if (!groupError.isEmpty())


    {


        result.message = groupError;


        return result;


    }


    if (entityGroups.empty())


    {


        result.message = QStringLiteral("请至少选择一个 CAD 特征");


        return result;


    }





    RobotTpStrategyPlanningResult merged;


    int groupIndex = 0;


    for (const std::vector<RobotTpStrategySelectedEntity>& group : entityGroups)


    {


        if (cachedPathPointGroups &&


            groupIndex >= static_cast<int>(cachedPathPointGroups->size()))


        {


            result.message = QStringLiteral("预览缓存与当前选择不一致");


            return result;


        }





        RobotTpStrategyPlanningContext context;


        context.environment = environment;


        context.recipe = recipe;





        QString resolveError;


        if (!robotTpStrategy::resolvePlanningEntities(context, group, resolveError))


        {


            result.message = resolveError;


            return result;


        }


        if (cachedPathPointGroups)


        {


            context.pathPoints = cachedPathPointGroups->at(static_cast<size_t>(groupIndex));


        }





        for (const RobotTpStrategyNodeSummary& node : recipe.nodes)


        {


            if (cachedPathPointGroups)


            {


                if (node.operationType != RobotTpStrategyOperationType::Create)


                {


                    continue;


                }


            }


            else if (!includeCreateNodes && node.operationType == RobotTpStrategyOperationType::Create)


            {


                continue;


            }





            QString nodeError;


            if (!executeNode(node, context, nodeError))


            {


                result.message = nodeError;


                return result;


            }


        }





        appendContextResult(context, merged);


        ++groupIndex;


    }





    if (merged.machiningPosesMm.empty() && merged.previewPosesMm.empty() &&


        merged.approachPosesMm.empty() && merged.retractPosesMm.empty())


    {


        result.message = QStringLiteral("规划完成，但未生成点位");


        return result;


    }





    merged.success = true;


    if (!merged.machiningPosesMm.empty())


    {


        merged.message =


            QStringLiteral("规划成功，生成 %1 个加工点").arg(merged.machiningPosesMm.size());


    }


    else


    {


        merged.message =


            QStringLiteral("规划成功，预显示 %1 个点").arg(merged.previewPosesMm.size());


    }


    return merged;


}


