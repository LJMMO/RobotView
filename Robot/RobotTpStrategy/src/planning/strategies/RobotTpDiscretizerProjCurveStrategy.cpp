#include "planning/RobotTpStrategyHelpers.h"
#include "planning/RobotTpStrategyRegistry.h"

#include "part/RobotOcctEdgeDiscretizer.h"
#include "part/RobotOcctEdgePicker.h"
#include "part/RobotOcctFacePicker.h"

#include <BRepAdaptor_Surface.hxx>
#include <BRep_Tool.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <Geom_Surface.hxx>
#include <Precision.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Vec.hxx>

class RobotTpDiscretizerProjCurveStrategy : public RobotTpStrategyBase
{
public:
    QString name() const override { return QStringLiteral("曲线投影离散策略"); }
    RobotTpStrategyOperationType operationType() const override
    {
        return RobotTpStrategyOperationType::Discrete;
    }

    bool process(RobotTpStrategyPlanningContext& context, QString& errorMessage) const override
    {
        const gp_Vec extraOffset(
            robotTpStrategy::ctxDouble(context, {QStringLiteral("原始曲线X方向偏移")}, 0.0),
            robotTpStrategy::ctxDouble(context, {QStringLiteral("原始曲线Y方向偏移")}, 0.0),
            robotTpStrategy::ctxDouble(context, {QStringLiteral("原始曲线Z方向偏移")}, 0.0));

        context.pathPoints.clear();
        bool processedAny = false;

        for (const RobotTpStrategySelectedEntity& entity : context.entities)
        {
            if (entity.featureKind != RobotTpFeatureKind::ProjectionCurve)
            {
                continue;
            }

            const TopoDS_Shape* shape = robotTpStrategy::resolvedShapeForDataObject(context, entity.dataObjectId);
            if (!shape)
            {
                errorMessage = QStringLiteral("未找到 CAD 实体: %1").arg(entity.displayName);
                return false;
            }

            const TopoDS_Edge edge = RobotOcctEdgePicker::edgeByIndex(*shape, entity.secondaryIndex);
            const TopoDS_Face face = RobotOcctFacePicker::faceByIndex(*shape, entity.primaryIndex);
            if (edge.IsNull() || face.IsNull())
            {
                errorMessage = QStringLiteral("投影曲线需要有效面索引与边索引 (%1)").arg(entity.displayName);
                return false;
            }

            std::vector<RobotOcctEdgeSample> edgeSamples;
            std::string occError;
            if (!RobotOcctEdgeDiscretizer::discretize(edge, context.discretizeStepMm, edgeSamples, occError))
            {
                errorMessage = QStringLiteral("曲线离散失败 (%1): %2")
                                   .arg(entity.displayName, QString::fromUtf8(occError.c_str()));
                return false;
            }

            const Handle(Geom_Surface) surface = BRep_Tool::Surface(face);
            BRepAdaptor_Surface adaptor(face);

            std::vector<RobotTpStrategyPathPoint> segment;
            for (const RobotOcctEdgeSample& edgeSample : edgeSamples)
            {
                gp_Pnt source = edgeSample.point.Translated(extraOffset);
                GeomAPI_ProjectPointOnSurf projector(source, surface);
                if (projector.NbPoints() <= 0)
                {
                    continue;
                }

                RobotTpStrategyPathPoint point;
                Standard_Real u = 0.0;
                Standard_Real v = 0.0;
                projector.Parameters(1, u, v);
                gp_Vec du;
                gp_Vec dv;
                adaptor.D1(u, v, point.shapePointMm, du, dv);
                point.shapeTangent = edgeSample.tangent;
                gp_Vec normal = du ^ dv;
                point.shapeNormal = normal.Magnitude() > Precision::Confusion()
                    ? gp_Dir(normal)
                    : gp_Dir(0.0, 0.0, 1.0);
                point.sourceDataObjectId = entity.dataObjectId;
                segment.push_back(point);
            }

            robotTpStrategy::maybeReversePathSegment(context, segment);
            context.pathPoints.insert(context.pathPoints.end(), segment.begin(), segment.end());
            processedAny = true;
        }

        if (!processedAny)
        {
            errorMessage = QStringLiteral("请至少选择一组面与投影边");
            return false;
        }
        return !context.pathPoints.empty();
    }
};

REGISTER_ROBOT_TP_STRATEGY(RobotTpDiscretizerProjCurveStrategy);
