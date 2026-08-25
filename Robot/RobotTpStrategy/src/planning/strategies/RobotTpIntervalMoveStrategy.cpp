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

class RobotTpIntervalMoveStrategy : public RobotTpStrategyBase
{
public:
    QString name() const override { return QStringLiteral("间隔移动策略"); }
    RobotTpStrategyOperationType operationType() const override
    {
        return RobotTpStrategyOperationType::Processing;
    }

    bool process(RobotTpStrategyPlanningContext& context, QString& errorMessage) const override
    {
        Q_UNUSED(errorMessage);
        const QString direction = robotTpStrategy::ctxString(context, {QStringLiteral("移动方向")}, QStringLiteral("无"));
        const int intervalPoints = robotTpStrategy::ctxInt(context, {QStringLiteral("间隔点数")}, 0);
        const double distanceMm = robotTpStrategy::ctxDouble(
            context, {QStringLiteral("移动距离(mm)"), QStringLiteral("移动距离")}, 0.0);
        if (direction == QStringLiteral("无") || intervalPoints <= 0 || std::abs(distanceMm) <= Precision::Confusion())
        {
            return true;
        }
        if (context.pathPoints.empty())
        {
            return true;
        }

        const QString frame = robotTpStrategy::ctxString(context, {QStringLiteral("移动基底坐标系")}, QStringLiteral("物体系"));
        const bool offsetFirst = robotTpStrategy::ctxBool(context, {QStringLiteral("起始点偏移")}, false);
        const int step = intervalPoints + 1;
        const size_t start = offsetFirst ? 0 : 1;
        for (size_t index = start; index < context.pathPoints.size(); index += static_cast<size_t>(step))
        {
            RobotTpStrategyPathPoint& point = context.pathPoints[index];
            const gp_Vec offset = (frame == QStringLiteral("世界系"))
                ? robotTpStrategy::worldAxisOffset(direction, distanceMm)
                : robotTpStrategy::toolAxisOffset(point, direction, distanceMm);
            point.shapePointMm.Translate(offset);
            point.hasPose = false;
        }
        return true;
    }
};

REGISTER_ROBOT_TP_STRATEGY(RobotTpIntervalMoveStrategy);
