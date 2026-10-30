#include "planning/RobotTpStrategyHelpers.h"
#include "planning/RobotTpStrategyRegistry.h"

#include "part/RobotOcctGeodesicFaceDiscretizer.h"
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
} // namespace

class RobotTpDiscretizerGeodesicFaceStrategy : public RobotTpStrategyBase
{
public:
    QString name() const override { return QStringLiteral("等测地线面离散策略"); }
    RobotTpStrategyOperationType operationType() const override
    {
        return RobotTpStrategyOperationType::Discrete;
    }

    bool process(RobotTpStrategyPlanningContext& context, QString& errorMessage) const override
    {
        context.pathPoints.clear();
        bool processedAny = false;
        const double sampleSpacing = robotTpStrategy::paramDouble(
            context.nodeParams,
            {QStringLiteral("采样间距(mm)"), QStringLiteral("采样间距")},
            context.faceStepMm);
        const QString connection = robotTpStrategy::paramString(
            context.nodeParams,
            {QStringLiteral("轨迹连接类型")},
            QStringLiteral("弓字型"));
        const bool zigzag = !connection.contains(QStringLiteral("Z")) && !connection.contains(QStringLiteral("之"));
        const bool reverseSegment = robotTpStrategy::paramBool(
            context.nodeParams,
            {QStringLiteral("反转单条轨迹")},
            false);

        if (mergeConnectedSurfaces(context))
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
                if (!RobotOcctGeodesicFaceDiscretizer::discretize(
                        faces,
                        context.faceStepMm,
                        sampleSpacing,
                        zigzag,
                        samples,
                        occError))
                {
                    errorMessage = QStringLiteral("等测地线面离散失败 (%1): %2")
                                       .arg(displayName, QString::fromUtf8(occError.c_str()));
                    return false;
                }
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
                    point.sourceDataObjectId = sourceId;
                    segment.push_back(point);
                }
                robotTpStrategy::maybeReversePathSegment(context, segment);
                if (reverseSegment)
                {
                    std::reverse(segment.begin(), segment.end());
                }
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
            if (!RobotOcctGeodesicFaceDiscretizer::discretize(
                    face,
                    context.faceStepMm,
                    sampleSpacing,
                    zigzag,
                    samples,
                    occError))
            {
                errorMessage = QStringLiteral("等测地线面离散失败 (%1): %2")
                                   .arg(entity.displayName, QString::fromUtf8(occError.c_str()));
                return false;
            }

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
                point.sourceDataObjectId = entity.dataObjectId;
                segment.push_back(point);
            }
            robotTpStrategy::maybeReversePathSegment(context, segment);
            if (reverseSegment)
            {
                std::reverse(segment.begin(), segment.end());
            }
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

REGISTER_ROBOT_TP_STRATEGY(RobotTpDiscretizerGeodesicFaceStrategy);
