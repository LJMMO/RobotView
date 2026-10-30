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

class RobotTpPositionMovementStrategy : public RobotTpStrategyBase
{
public:
    QString name() const override { return QStringLiteral("移动变换策略"); }
    RobotTpStrategyOperationType operationType() const override
    {
        return RobotTpStrategyOperationType::Processing;
    }

    bool process(RobotTpStrategyPlanningContext& context, QString& errorMessage) const override
    {
        const QString direction = robotTpStrategy::ctxString(context, {QStringLiteral("移动方向")}, QStringLiteral("无"));
        if (direction == QStringLiteral("无"))
        {
            return true;
        }
        if (!robotTpStrategy::requirePath(context, errorMessage, QStringLiteral("移动变换")))
        {
            return false;
        }

        const QString frame = robotTpStrategy::ctxString(context, {QStringLiteral("移动基底坐标系")}, QStringLiteral("物体系"));
        const double startMm = robotTpStrategy::ctxDouble(
            context, {QStringLiteral("起点移动距离(mm)"), QStringLiteral("起点移动距离")}, 0.0);
        const double endMm = robotTpStrategy::ctxDouble(
            context, {QStringLiteral("终点移动距离(mm)"), QStringLiteral("终点移动距离")}, 0.0);
        int begin = 0;
        int end = 0;
        robotTpStrategy::resolveIndexRange(
            static_cast<int>(context.pathPoints.size()),
            robotTpStrategy::ctxInt(context, {QStringLiteral("起点编号")}, 0),
            robotTpStrategy::ctxInt(context, {QStringLiteral("终点编号")}, 0),
            begin,
            end);

        const int count = end - begin + 1;
        const double delta = count > 1 ? (endMm - startMm) / static_cast<double>(count - 1) : 0.0;
        for (int index = begin; index <= end; ++index)
        {
            RobotTpStrategyPathPoint& point = context.pathPoints[static_cast<size_t>(index)];
            const double distance = startMm + delta * static_cast<double>(index - begin);
            const gp_Vec offset = (frame == QStringLiteral("世界系"))
                ? robotTpStrategy::worldAxisOffset(direction, distance)
                : robotTpStrategy::toolAxisOffset(point, direction, distance);
            point.shapePointMm.Translate(offset);
            point.hasPose = false;
        }
        return true;
    }
};

REGISTER_ROBOT_TP_STRATEGY(RobotTpPositionMovementStrategy);
