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

class RobotTpPostureRotationStrategy : public RobotTpStrategyBase
{
public:
    QString name() const override { return QStringLiteral("旋转变换策略"); }
    RobotTpStrategyOperationType operationType() const override
    {
        return RobotTpStrategyOperationType::Processing;
    }

    bool process(RobotTpStrategyPlanningContext& context, QString& errorMessage) const override
    {
        const QString direction = robotTpStrategy::ctxString(context, {QStringLiteral("旋转方向")}, QStringLiteral("无"));
        if (direction == QStringLiteral("无"))
        {
            return true;
        }
        if (!robotTpStrategy::requirePath(context, errorMessage, QStringLiteral("旋转变换")))
        {
            return false;
        }

        const QString frame = robotTpStrategy::ctxString(context, {QStringLiteral("旋转基底坐标系")}, QStringLiteral("物体系"));
        const double startDeg = robotTpStrategy::ctxDouble(
            context, {QStringLiteral("起点旋转角度(°)"), QStringLiteral("起点旋转角度")}, 0.0);
        const double endDeg = robotTpStrategy::ctxDouble(
            context, {QStringLiteral("终点旋转角度(°)"), QStringLiteral("终点旋转角度")}, 0.0);
        int begin = 0;
        int end = 0;
        robotTpStrategy::resolveIndexRange(
            static_cast<int>(context.pathPoints.size()),
            robotTpStrategy::ctxInt(context, {QStringLiteral("起点编号")}, 0),
            robotTpStrategy::ctxInt(context, {QStringLiteral("终点编号")}, 0),
            begin,
            end);

        const int count = end - begin + 1;
        const double startRad = startDeg * M_PI / 180.0;
        const double endRad = endDeg * M_PI / 180.0;
        const double delta = count > 1 ? (endRad - startRad) / static_cast<double>(count - 1) : 0.0;

        for (int index = begin; index <= end; ++index)
        {
            RobotTpStrategyPathPoint& point = context.pathPoints[static_cast<size_t>(index)];
            const double angle = startRad + delta * static_cast<double>(index - begin);
            gp_Dir axisDir;
            if (frame == QStringLiteral("世界系"))
            {
                if (direction == QStringLiteral("X"))
                {
                    axisDir = gp_Dir(1.0, 0.0, 0.0);
                }
                else if (direction == QStringLiteral("Y"))
                {
                    axisDir = gp_Dir(0.0, 1.0, 0.0);
                }
                else if (direction == QStringLiteral("Z"))
                {
                    axisDir = gp_Dir(0.0, 0.0, 1.0);
                }
                else
                {
                    axisDir = point.shapeNormal;
                }
            }
            else
            {
                if (direction == QStringLiteral("X"))
                {
                    axisDir = gp_Dir(robotTpStrategy::toolAxisX(point.shapeTangent));
                }
                else if (direction == QStringLiteral("Y"))
                {
                    axisDir = gp_Dir(robotTpStrategy::toolAxisY(point.shapeTangent, point.shapeNormal));
                }
                else
                {
                    axisDir = point.shapeNormal;
                }
            }

            const gp_Ax1 axis(point.shapePointMm, axisDir);
            if (direction == QStringLiteral("X"))
            {
                point.shapeNormal = robotTpStrategy::rotateDir(point.shapeNormal, axis, angle);
            }
            else if (direction == QStringLiteral("Y"))
            {
                point.shapeTangent = robotTpStrategy::rotateDir(point.shapeTangent, axis, angle);
                point.shapeNormal = robotTpStrategy::rotateDir(point.shapeNormal, axis, angle);
            }
            else
            {
                point.shapeTangent = robotTpStrategy::rotateDir(point.shapeTangent, axis, angle);
            }
            point.hasPose = false;
        }
        return true;
    }
};

REGISTER_ROBOT_TP_STRATEGY(RobotTpPostureRotationStrategy);
