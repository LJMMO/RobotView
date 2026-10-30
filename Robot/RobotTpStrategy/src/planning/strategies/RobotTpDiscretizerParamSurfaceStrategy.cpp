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

class RobotTpDiscretizerParamSurfaceStrategy : public RobotTpStrategyBase
{
public:
    QString name() const override { return QStringLiteral("参数面离散策略"); }
    RobotTpStrategyOperationType operationType() const override
    {
        return RobotTpStrategyOperationType::Discrete;
    }

    bool process(RobotTpStrategyPlanningContext& context, QString& errorMessage) const override
    {
        const double alphaDeg = robotTpStrategy::ctxDouble(
            context,
            {QStringLiteral("离散方向偏转角(度)"), QStringLiteral("离散方向偏转角")},
            0.0);
        const int dir1Count = std::max(
            2,
            robotTpStrategy::ctxInt(context, {QStringLiteral("方向1最大离散点数")}, 10));
        const int dir2Count = std::max(
            2,
            robotTpStrategy::ctxInt(context, {QStringLiteral("方向2最大离散点数"), QStringLiteral("方向2最大离散线数")}, 10));
        const double dir1OffsetPct = robotTpStrategy::ctxDouble(context, {QStringLiteral("方向1偏移(%)"), QStringLiteral("方向1偏移")}, 0.0);
        const double dir2OffsetPct = robotTpStrategy::ctxDouble(context, {QStringLiteral("方向2偏移(%)"), QStringLiteral("方向2偏移")}, 0.0);
        const QString connection = robotTpStrategy::ctxString(context, {QStringLiteral("轨迹连接方式")}, QStringLiteral("Z字形"));
        const bool zigzag = connection.contains(QStringLiteral("Z"));

        context.pathPoints.clear();
        bool processedAny = false;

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
                if (!RobotOcctFaceDiscretizer::discretizeConnected(
                        faces,
                        dir1Count,
                        dir2Count,
                        zigzag,
                        samples,
                        occError))
                {
                    errorMessage = QStringLiteral("连续曲面离散失败 (%1): %2")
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

            std::vector<RobotTpStrategyPathPoint> segment;
            if (!discretizeFace(
                    face,
                    entity.dataObjectId,
                    alphaDeg,
                    dir1Count,
                    dir2Count,
                    dir1OffsetPct,
                    dir2OffsetPct,
                    zigzag,
                    segment,
                    errorMessage))
            {
                if (!errorMessage.isEmpty())
                {
                    errorMessage = QStringLiteral("%1 (%2)").arg(errorMessage, entity.displayName);
                }
                return false;
            }

            robotTpStrategy::maybeReversePathSegment(context, segment);
            context.pathPoints.insert(context.pathPoints.end(), segment.begin(), segment.end());
            processedAny = true;
        }

        if (!processedAny)
        {
            errorMessage = QStringLiteral("请至少选择一个面");
            return false;
        }
        if (context.pathPoints.empty())
        {
            errorMessage = QStringLiteral("参数面离散未生成有效点");
            return false;
        }
        return true;
    }

private:
    static bool discretizeFace(
        const TopoDS_Face& face,
        const QString& sourceDataObjectId,
        double alphaDeg,
        int dir1Count,
        int dir2Count,
        double dir1OffsetPct,
        double dir2OffsetPct,
        bool zigzag,
        std::vector<RobotTpStrategyPathPoint>& outPoints,
        QString& errorMessage)
    {
        outPoints.clear();

        double uMin = 0.0;
        double uMax = 1.0;
        double vMin = 0.0;
        double vMax = 1.0;
        BRepTools::UVBounds(face, uMin, uMax, vMin, vMax);

        const Handle(Geom_Surface) surface = BRep_Tool::Surface(face);
        if (surface.IsNull())
        {
            errorMessage = QStringLiteral("无法获取面的几何曲面");
            return false;
        }

        gp_XY uBound(uMin, uMax);
        gp_XY vBound(vMin, vMax);
        gp_Pnt2d startUv;
        gp_Vec2d dir1Uv;
        gp_Vec2d dir2Uv;
        calculateUvFrame(alphaDeg * M_PI / 180.0, uBound, vBound, startUv, dir1Uv, dir2Uv);
        startUv.Translate(dir1Uv * (dir1OffsetPct / 100.0));
        startUv.Translate(dir2Uv * (dir2OffsetPct / 100.0));

        gp_Vec2d deltaDir1 = dir1Count > 1 ? dir1Uv.Divided(dir1Count - 1.0) : gp_Vec2d(0.0, 0.0);
        const gp_Vec2d deltaDir2 = dir2Count > 1 ? dir2Uv.Divided(dir2Count - 1.0) : gp_Vec2d(0.0, 0.0);

        BRepClass_FaceClassifier classifier;
        gp_Pnt2d uvDir1Start = startUv;
        for (int j = 0; j < dir2Count; ++j)
        {
            double u = uvDir1Start.X();
            double v = uvDir1Start.Y();
            std::vector<RobotTpStrategyPathPoint> row;
            for (int i = 0; i < dir1Count; ++i)
            {
                if (u + 1.0e-6 >= uMin && u - 1.0e-6 <= uMax && v + 1.0e-6 >= vMin && v - 1.0e-6 <= vMax)
                {
                    gp_Pnt2d uvCurrent(u, v);
                    classifier.Perform(face, uvCurrent, 1.0e-6);
                    const TopAbs_State state = classifier.State();
                    if (state == TopAbs_IN || state == TopAbs_ON)
                    {
                        gp_Pnt point;
                        gp_Vec du;
                        gp_Vec dv;
                        surface->D1(u, v, point, du, dv);
                        RobotTpStrategyPathPoint sample;
                        sample.shapePointMm = point;
                        sample.shapeTangent = du.Magnitude() > Precision::Confusion()
                            ? gp_Dir(du)
                            : gp_Dir(1.0, 0.0, 0.0);
                        gp_Vec normal = du ^ dv;
                        sample.shapeNormal = normal.Magnitude() > Precision::Confusion()
                            ? gp_Dir(normal)
                            : gp_Dir(0.0, 0.0, 1.0);
                        sample.sourceDataObjectId = sourceDataObjectId;
                        row.push_back(sample);
                    }
                }
                u += deltaDir1.X();
                v += deltaDir1.Y();
            }

            if (zigzag && (j % 2) == 1)
            {
                robotTpStrategy::reversePath(row);
            }
            outPoints.insert(outPoints.end(), row.begin(), row.end());
            uvDir1Start.Translate(deltaDir2);
            if (zigzag)
            {
                deltaDir1.Reverse();
            }
        }

        if (outPoints.empty())
        {
            errorMessage = QStringLiteral("参数面离散未生成有效点");
            return false;
        }
        return true;
    }

    static void calculateUvFrame(
        double alphaRad,
        const gp_XY& uBound,
        const gp_XY& vBound,
        gp_Pnt2d& startUv,
        gp_Vec2d& dir1Uv,
        gp_Vec2d& dir2Uv)
    {
        const double uMin = uBound.X();
        const double uMax = uBound.Y();
        const double vMin = vBound.X();
        const double vMax = vBound.Y();
        const double uLength = uMax - uMin;
        const double vLength = vMax - vMin;

        double angle = alphaRad;
        if (angle > M_PI)
        {
            angle = std::fmod(angle + M_PI, 2.0 * M_PI) - M_PI;
        }
        else if (angle < -M_PI)
        {
            angle = std::fmod(angle - M_PI, 2.0 * M_PI) + M_PI;
        }

        const double absSin = std::abs(std::sin(angle));
        const double absCos = std::abs(std::cos(angle));
        const double uSin = uLength * absSin;
        const double uCos = uLength * absCos;
        const double vSin = vLength * absSin;
        const double vCos = vLength * absCos;

        if (-(M_PI / 2.0) <= angle && angle < 0.0)
        {
            startUv.SetCoord(uMin - vCos * absSin, vMax - vCos * absCos);
            const double length1 = vSin + uCos;
            dir1Uv.SetCoord(length1 * absCos, -length1 * absSin);
            const double length2 = vCos + uSin;
            dir2Uv.SetCoord(length2 * absSin, length2 * absCos);
        }
        else if (0.0 <= angle && angle < (M_PI / 2.0))
        {
            startUv.SetCoord(uMin + uSin * absSin, vMin - uSin * absCos);
            const double length1 = uCos + vSin;
            dir1Uv.SetCoord(length1 * absCos, length1 * absSin);
            const double length2 = uSin + vCos;
            dir2Uv.SetCoord(-length2 * absSin, length2 * absCos);
        }
        else if ((M_PI / 2.0) <= angle && angle <= M_PI)
        {
            startUv.SetCoord(uMax + vCos * absSin, vMin + vCos * absCos);
            const double length1 = vSin + uCos;
            dir1Uv.SetCoord(-length1 * absCos, length1 * absSin);
            const double length2 = vCos + uSin;
            dir2Uv.SetCoord(-length2 * absSin, -length2 * absCos);
        }
        else
        {
            startUv.SetCoord(uMax - uSin * absSin, vMax + uSin * absCos);
            const double length1 = uCos + vSin;
            dir1Uv.SetCoord(-length1 * absCos, -length1 * absSin);
            const double length2 = uSin + vCos;
            dir2Uv.SetCoord(length2 * absSin, -length2 * absCos);
        }
    }
};

REGISTER_ROBOT_TP_STRATEGY(RobotTpDiscretizerParamSurfaceStrategy);
