#include "planning/RobotTpStrategyHelpers.h"
#include "planning/RobotTpStrategyRegistry.h"

#include "part/RobotOcctFaceDiscretizer.h"
#include "part/RobotOcctFacePicker.h"

#include <Precision.hxx>
#include <TopoDS_Face.hxx>

#include <vector>

namespace
{
bool mergeConnectedSurfaces(const RobotTpStrategyPlanningContext& context)
{
    return robotTpStrategy::paramString(
               context.nodeParams,
               {QStringLiteral("曲面离散方式")},
               QStringLiteral("分开离散"))
        .contains(QStringLiteral("合并"));
}

std::vector<RobotTpStrategyPathPoint> pathFromSamples(
    const std::vector<RobotOcctEdgeSample>& samples,
    const QString& sourceDataObjectId)
{
    std::vector<RobotTpStrategyPathPoint> segment;
    segment.reserve(samples.size());
    for (size_t index = 0; index < samples.size(); ++index)
    {
        RobotTpStrategyPathPoint point;
        point.shapePointMm = samples[index].point;
        point.shapeNormal = samples[index].tangent;
        if (index + 1 < samples.size())
        {
            gp_Vec tangent(samples[index].point, samples[index + 1].point);
            point.shapeTangent = tangent.Magnitude() > Precision::Confusion()
                ? gp_Dir(tangent)
                : gp_Dir(1.0, 0.0, 0.0);
        }
        else
        {
            point.shapeTangent = gp_Dir(1.0, 0.0, 0.0);
        }
        point.sourceDataObjectId = sourceDataObjectId;
        segment.push_back(point);
    }
    return segment;
}
} // namespace

class RobotTpDiscretizerFaceStrategy : public RobotTpStrategyBase
{
public:
    QString name() const override { return QStringLiteral("面离散策略"); }
    RobotTpStrategyOperationType operationType() const override
    {
        return RobotTpStrategyOperationType::Discrete;
    }

    bool process(RobotTpStrategyPlanningContext& context, QString& errorMessage) const override
    {
        context.pathPoints.clear();
        bool processedAny = false;
        const bool mergeSurfaces = mergeConnectedSurfaces(context);
        if (mergeSurfaces)
        {
            std::vector<TopoDS_Face> faces;
            QString sourceId;
            QString displayName;
            for (const RobotTpStrategySelectedEntity& entity : context.entities)
            {
                if (entity.featureKind != RobotTpFeatureKind::Face)
                {
                    continue;
                }
                const TopoDS_Shape* shape = robotTpStrategy::resolvedShapeForDataObject(context, entity.dataObjectId);
                if (!shape)
                {
                    errorMessage = QStringLiteral("未找到 CAD 实体: %1").arg(entity.displayName);
                    return false;
                }
                const TopoDS_Face face = RobotOcctFacePicker::faceByIndex(*shape, entity.primaryIndex);
                if (face.IsNull())
                {
                    errorMessage = QStringLiteral("面索引无效: %1 (#%2)")
                                       .arg(entity.displayName)
                                       .arg(entity.primaryIndex);
                    return false;
                }
                faces.push_back(face);
                sourceId = entity.dataObjectId;
                displayName = entity.displayName;
            }
            if (faces.size() >= 2)
            {
                std::vector<RobotOcctEdgeSample> samples;
                std::string occError;
                if (!RobotOcctFaceDiscretizer::discretizeConnected(faces, context.faceStepMm, samples, occError))
                {
                    errorMessage = QStringLiteral("连续曲面离散失败 (%1): %2")
                                       .arg(displayName, QString::fromUtf8(occError.c_str()));
                    return false;
                }
                std::vector<RobotTpStrategyPathPoint> segment = pathFromSamples(samples, sourceId);
                robotTpStrategy::maybeReversePathSegment(context, segment);
                context.pathPoints.insert(context.pathPoints.end(), segment.begin(), segment.end());
                return !context.pathPoints.empty();
            }
        }

        for (const RobotTpStrategySelectedEntity& entity : context.entities)
        {
            if (entity.featureKind != RobotTpFeatureKind::Face)
            {
                continue;
            }

            const TopoDS_Shape* shape = robotTpStrategy::resolvedShapeForDataObject(context, entity.dataObjectId);
            if (!shape)
            {
                errorMessage = QStringLiteral("未找到 CAD 实体: %1").arg(entity.displayName);
                return false;
            }

            const TopoDS_Face face = RobotOcctFacePicker::faceByIndex(*shape, entity.primaryIndex);
            if (face.IsNull())
            {
                errorMessage = QStringLiteral("面索引无效: %1 (#%2)")
                                   .arg(entity.displayName)
                                   .arg(entity.primaryIndex);
                return false;
            }

            std::vector<RobotOcctEdgeSample> samples;
            std::string occError;
            if (!RobotOcctFaceDiscretizer::discretize(face, context.faceStepMm, samples, occError))
            {
                errorMessage = QStringLiteral("面离散化失败 (%1): %2")
                                   .arg(entity.displayName, QString::fromUtf8(occError.c_str()));
                return false;
            }

            std::vector<RobotTpStrategyPathPoint> segment =
                pathFromSamples(samples, entity.dataObjectId);
            robotTpStrategy::maybeReversePathSegment(context, segment);
            context.pathPoints.insert(context.pathPoints.end(), segment.begin(), segment.end());
            processedAny = true;
        }

        if (!processedAny)
        {
            errorMessage = QStringLiteral("请至少选择一个面");
            return false;
        }
        return !context.pathPoints.empty();
    }
};

REGISTER_ROBOT_TP_STRATEGY(RobotTpDiscretizerFaceStrategy);
