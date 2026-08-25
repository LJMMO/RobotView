#include "planning/RobotTpStrategyHelpers.h"
#include "planning/RobotTpStrategyRegistry.h"

#include "part/RobotOcctEdgeChainBuilder.h"
#include "part/RobotOcctEdgeDiscretizer.h"
#include "part/RobotOcctEdgePicker.h"

#include <Precision.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Wire.hxx>

namespace
{
std::vector<int> edgeIndicesForEntity(const RobotTpStrategySelectedEntity& entity)
{
    if (!entity.edgeChainIndices.empty())
    {
        return entity.edgeChainIndices;
    }
    return {entity.primaryIndex};
}

bool discretizeEntityEdges(
    const RobotTpStrategyPlanningContext& context,
    const RobotTpStrategySelectedEntity& entity,
    const TopoDS_Shape& shape,
    std::vector<RobotOcctEdgeSample>& outSamples,
    QString& errorMessage)
{
    const std::vector<int> chain = edgeIndicesForEntity(entity);
    if (chain.empty())
    {
        errorMessage = QStringLiteral("边索引无效: %1").arg(entity.displayName);
        return false;
    }

    std::string occError;
    if (chain.size() == 1)
    {
        const TopoDS_Edge edge = RobotOcctEdgePicker::edgeByIndex(shape, chain.front());
        if (edge.IsNull())
        {
            errorMessage = QStringLiteral("边索引无效: %1 (#%2)")
                               .arg(entity.displayName)
                               .arg(chain.front());
            return false;
        }
        return RobotOcctEdgeDiscretizer::discretize(edge, context.discretizeStepMm, outSamples, occError);
    }

    TopoDS_Wire wire;
    if (!RobotOcctEdgeChainBuilder::buildOrderedWire(shape, chain, wire, 1.0e-3, occError))
    {
        errorMessage = QStringLiteral("边线连接失败 (%1): %2")
                           .arg(entity.displayName, QString::fromUtf8(occError.c_str()));
        return false;
    }

    if (!RobotOcctEdgeDiscretizer::discretizeWire(wire, context.discretizeStepMm, outSamples, occError))
    {
        errorMessage = QStringLiteral("折线离散化失败 (%1): %2")
                           .arg(entity.displayName, QString::fromUtf8(occError.c_str()));
        return false;
    }
    return true;
}
} // namespace

class RobotTpDiscretizerEdgeStrategy : public RobotTpStrategyBase
{
public:
    QString name() const override { return QStringLiteral("边线离散策略"); }
    RobotTpStrategyOperationType operationType() const override
    {
        return RobotTpStrategyOperationType::Discrete;
    }

    bool process(RobotTpStrategyPlanningContext& context, QString& errorMessage) const override
    {
        context.pathPoints.clear();
        bool processedAny = false;

        for (const RobotTpStrategySelectedEntity& entity : context.entities)
        {
            if (entity.featureKind != RobotTpFeatureKind::Edge)
            {
                continue;
            }

            const TopoDS_Shape* shape = robotTpStrategy::resolvedShapeForDataObject(context, entity.dataObjectId);
            if (!shape)
            {
                errorMessage = QStringLiteral("未找到 CAD 实体: %1").arg(entity.displayName);
                return false;
            }

            std::vector<RobotOcctEdgeSample> samples;
            if (!discretizeEntityEdges(context, entity, *shape, samples, errorMessage))
            {
                return false;
            }

            std::vector<RobotTpStrategyPathPoint> segment;
            segment.reserve(samples.size());
            for (const RobotOcctEdgeSample& sample : samples)
            {
                RobotTpStrategyPathPoint point;
                point.shapePointMm = sample.point;
                point.shapeTangent = sample.tangent;
                point.shapeNormal = gp_Dir(0.0, 0.0, 1.0);
                point.sourceDataObjectId = entity.dataObjectId;
                segment.push_back(point);
            }
            robotTpStrategy::maybeReversePathSegment(context, segment);
            context.pathPoints.insert(context.pathPoints.end(), segment.begin(), segment.end());
            processedAny = true;
        }

        if (!processedAny)
        {
            errorMessage = QStringLiteral("请至少选择一条边线");
            return false;
        }
        return !context.pathPoints.empty();
    }
};

REGISTER_ROBOT_TP_STRATEGY(RobotTpDiscretizerEdgeStrategy);
