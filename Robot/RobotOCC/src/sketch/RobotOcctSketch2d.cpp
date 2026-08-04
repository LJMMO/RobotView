#include "sketch/RobotOcctSketch2d.h"

#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <GC_MakeCircle.hxx>
#include <gp_Ax2.hxx>
#include <gp_Circ.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>
#include <TopoDS_Wire.hxx>

#include <cmath>
#include <sstream>

namespace
{
    gp_Pnt sketchPointToWorld(const gp_Ax3& placement, double x, double y)
    {
        const gp_Pnt origin = placement.Location();
        const gp_Vec xDir = gp_Vec(placement.XDirection()) * x;
        const gp_Vec yDir = gp_Vec(placement.YDirection()) * y;
        return origin.Translated(xDir + yDir);
    }
}

void RobotOcctSketch2d::setStandardPlane(RobotOcctSketchPlaneKind kind)
{
    plane_ = RobotOcctSketchPlane::standardPlane(kind);
}

void RobotOcctSketch2d::setPlane(const RobotOcctSketchPlane& plane)
{
    plane_ = plane;
}

std::string RobotOcctSketch2d::nextEntityId()
{
    std::ostringstream stream;
    stream << "ent_" << (++entityCounter_);
    return stream.str();
}

std::string RobotOcctSketch2d::addLine(double x1, double y1, double x2, double y2)
{
    RobotOcctSketchEntity2d entity;
    entity.id = nextEntityId();
    entity.kind = RobotOcctSketchEntityKind::Line;
    entity.line = {x1, y1, x2, y2};
    entities_.push_back(entity);
    return entity.id;
}

std::string RobotOcctSketch2d::addCircle(double cx, double cy, double radius)
{
    RobotOcctSketchEntity2d entity;
    entity.id = nextEntityId();
    entity.kind = RobotOcctSketchEntityKind::Circle;
    entity.circle = {cx, cy, radius};
    entities_.push_back(entity);
    return entity.id;
}

std::string RobotOcctSketch2d::addRectangle(double x1, double y1, double x2, double y2)
{
    const double minX = std::min(x1, x2);
    const double maxX = std::max(x1, x2);
    const double minY = std::min(y1, y2);
    const double maxY = std::max(y1, y2);
    addLine(minX, minY, maxX, minY);
    addLine(maxX, minY, maxX, maxY);
    addLine(maxX, maxY, minX, maxY);
    addLine(minX, maxY, minX, minY);
    return entities_.back().id;
}

void RobotOcctSketch2d::clearEntities()
{
    entities_.clear();
}

bool RobotOcctSketch2d::buildPlanarWire(TopoDS_Wire& outWire, std::string& errorMessage) const
{
    errorMessage.clear();
    if (entities_.empty())
    {
        errorMessage = "草图为空";
        return false;
    }

    const gp_Ax3 placement = plane_.resolvePlacement();
    BRepBuilderAPI_MakeWire wireMaker;

    for (const RobotOcctSketchEntity2d& entity : entities_)
    {
        switch (entity.kind)
        {
        case RobotOcctSketchEntityKind::Line:
        {
            const gp_Pnt p0 = sketchPointToWorld(placement, entity.line.x1, entity.line.y1);
            const gp_Pnt p1 = sketchPointToWorld(placement, entity.line.x2, entity.line.y2);
            if (p0.Distance(p1) <= 1.0e-9)
            {
                continue;
            }
            wireMaker.Add(BRepBuilderAPI_MakeEdge(p0, p1));
            break;
        }
        case RobotOcctSketchEntityKind::Circle:
        {
            if (entity.circle.radius <= 1.0e-9)
            {
                continue;
            }
            const gp_Pnt center = sketchPointToWorld(placement, entity.circle.cx, entity.circle.cy);
            gp_Ax2 circleAxis(center, placement.Direction(), placement.XDirection());
            wireMaker.Add(BRepBuilderAPI_MakeEdge(gp_Circ(circleAxis, entity.circle.radius)));
            break;
        }
        default:
            break;
        }
    }

    if (!wireMaker.IsDone())
    {
        errorMessage = "无法从草图生成轮廓线";
        return false;
    }

    outWire = wireMaker.Wire();
    return true;
}
