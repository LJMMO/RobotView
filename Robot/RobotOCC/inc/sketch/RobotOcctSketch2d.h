#ifndef _ROBOTOCC_SKETCH_2D_H_
#define _ROBOTOCC_SKETCH_2D_H_
#include "RobotExport.h"

#include "part/RobotOcctModelingTypes.h"
#include "sketch/RobotOcctSketchPlane.h"

#include <string>
#include <vector>

struct ROBOTOCC_API RobotOcctSketchLine2d
{
    double x1 = 0.0;
    double y1 = 0.0;
    double x2 = 0.0;
    double y2 = 0.0;
};

struct ROBOTOCC_API RobotOcctSketchCircle2d
{
    double cx = 0.0;
    double cy = 0.0;
    double radius = 0.0;
};

struct ROBOTOCC_API RobotOcctSketchEntity2d
{
    std::string id;
    RobotOcctSketchEntityKind kind = RobotOcctSketchEntityKind::Line;
    RobotOcctSketchLine2d line;
    RobotOcctSketchCircle2d circle;
};

class ROBOTOCC_API RobotOcctSketch2d
{
public:
    const RobotOcctSketchPlane& plane() const { return plane_; }
    RobotOcctSketchPlane& plane() { return plane_; }
    const std::vector<RobotOcctSketchEntity2d>& entities() const { return entities_; }

    void setStandardPlane(RobotOcctSketchPlaneKind kind);
    void setPlane(const RobotOcctSketchPlane& plane);

    std::string addLine(double x1, double y1, double x2, double y2);
    std::string addCircle(double cx, double cy, double radius);
    std::string addRectangle(double x1, double y1, double x2, double y2);
    void clearEntities();

    bool buildPlanarWire(class TopoDS_Wire& outWire, std::string& errorMessage) const;

private:
    std::string nextEntityId();

    RobotOcctSketchPlane plane_;
    std::vector<RobotOcctSketchEntity2d> entities_;
    int entityCounter_ = 0;
};

#endif // _ROBOTOCC_SKETCH_2D_H_
