#ifndef _ROBOTOCC_FEATURES_H_
#define _ROBOTOCC_FEATURES_H_
#include "RobotExport.h"

#include "part/RobotOcctFeature.h"
#include "sketch/RobotOcctSketch2d.h"

#include <TopoDS_Shape.hxx>

class ROBOTOCC_API RobotOcctImportBaseFeature : public RobotOcctFeature
{
public:
    RobotOcctImportBaseFeature(std::string id, std::string name, TopoDS_Shape baseShape);

    const TopoDS_Shape& baseShape() const { return baseShape_; }

    std::unique_ptr<RobotOcctFeature> clone() const override;
    bool rebuild(RobotOcctPartRebuildContext& context, std::string& errorMessage) const override;

private:
    TopoDS_Shape baseShape_;
};

class ROBOTOCC_API RobotOcctSketchFeature : public RobotOcctFeature
{
public:
    RobotOcctSketchFeature(std::string id, std::string name);

    RobotOcctSketch2d& sketch() { return sketch_; }
    const RobotOcctSketch2d& sketch() const { return sketch_; }

    std::unique_ptr<RobotOcctFeature> clone() const override;
    bool rebuild(RobotOcctPartRebuildContext& context, std::string& errorMessage) const override;

private:
    RobotOcctSketch2d sketch_;
};

class ROBOTOCC_API RobotOcctExtrudeFeature : public RobotOcctFeature
{
public:
    RobotOcctExtrudeFeature(
        std::string id,
        std::string name,
        RobotOcctFeatureKind kind,
        std::string sketchFeatureId);

    const std::string& sketchFeatureId() const { return sketchFeatureId_; }
    double depth() const { return depth_; }
    RobotOcctExtrudeDirection direction() const { return direction_; }

    void setDepth(double depth) { depth_ = depth; }
    void setDirection(RobotOcctExtrudeDirection direction) { direction_ = direction; }

    std::unique_ptr<RobotOcctFeature> clone() const override;
    bool rebuild(RobotOcctPartRebuildContext& context, std::string& errorMessage) const override;

private:
    std::string sketchFeatureId_;
    double depth_ = 10.0;
    RobotOcctExtrudeDirection direction_ = RobotOcctExtrudeDirection::OneSide;
};

class ROBOTOCC_API RobotOcctRevolveFeature : public RobotOcctFeature
{
public:
    RobotOcctRevolveFeature(
        std::string id,
        std::string name,
        RobotOcctFeatureKind kind,
        std::string sketchFeatureId);

    const std::string& sketchFeatureId() const { return sketchFeatureId_; }
    double angleDegrees() const { return angleDegrees_; }
    void setAngleDegrees(double angle) { angleDegrees_ = angle; }

    std::unique_ptr<RobotOcctFeature> clone() const override;
    bool rebuild(RobotOcctPartRebuildContext& context, std::string& errorMessage) const override;

private:
    std::string sketchFeatureId_;
    double angleDegrees_ = 360.0;
};

class ROBOTOCC_API RobotOcctFilletFeature : public RobotOcctFeature
{
public:
    RobotOcctFilletFeature(std::string id, std::string name, double radius);

    double radius() const { return radius_; }
    void setRadius(double radius) { radius_ = radius; }
    const std::vector<int>& edgeIndices() const { return edgeIndices_; }
    void setEdgeIndices(const std::vector<int>& indices) { edgeIndices_ = indices; }
    void addEdgeIndex(int index);

    std::unique_ptr<RobotOcctFeature> clone() const override;
    bool rebuild(RobotOcctPartRebuildContext& context, std::string& errorMessage) const override;

private:
    double radius_ = 1.0;
    std::vector<int> edgeIndices_;
};

class ROBOTOCC_API RobotOcctChamferFeature : public RobotOcctFeature
{
public:
    RobotOcctChamferFeature(std::string id, std::string name, double distance);

    double distance() const { return distance_; }
    void setDistance(double distance) { distance_ = distance; }
    const std::vector<int>& edgeIndices() const { return edgeIndices_; }
    void setEdgeIndices(const std::vector<int>& indices) { edgeIndices_ = indices; }
    void addEdgeIndex(int index);

    std::unique_ptr<RobotOcctFeature> clone() const override;
    bool rebuild(RobotOcctPartRebuildContext& context, std::string& errorMessage) const override;

private:
    double distance_ = 1.0;
    std::vector<int> edgeIndices_;
};

const RobotOcctSketchFeature* findSketchFeature(
    const std::vector<std::unique_ptr<RobotOcctFeature>>& features,
    const std::string& featureId);

bool ROBOTOCC_API robotOcctApplyModelingFeature(
    const RobotOcctFeature& feature,
    const std::vector<std::unique_ptr<RobotOcctFeature>>& allFeatures,
    RobotOcctPartRebuildContext& context,
    std::string& errorMessage);

#endif // _ROBOTOCC_FEATURES_H_
