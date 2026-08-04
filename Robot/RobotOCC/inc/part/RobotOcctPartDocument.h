#ifndef _ROBOTOCC_PART_DOCUMENT_H_
#define _ROBOTOCC_PART_DOCUMENT_H_
#include "RobotExport.h"

#include "part/RobotOcctFeature.h"
#include "part/RobotOcctFeatures.h"
#include "sketch/RobotOcctSketchPlane.h"

#include <memory>
#include <string>
#include <vector>

#include <TopoDS_Shape.hxx>

class ROBOTOCC_API RobotOcctPartDocument
{
public:
    RobotOcctPartDocument(const RobotOcctPartDocument&) = delete;
    RobotOcctPartDocument& operator=(const RobotOcctPartDocument&) = delete;
    RobotOcctPartDocument(RobotOcctPartDocument&&) noexcept = default;
    RobotOcctPartDocument& operator=(RobotOcctPartDocument&&) noexcept = default;

    const std::string& partId() const { return partId_; }
    const std::string& linkedModelId() const { return linkedModelId_; }
    const std::vector<std::unique_ptr<RobotOcctFeature>>& features() const { return features_; }

    void setLinkedModelId(const std::string& modelId) { linkedModelId_ = modelId; }

    RobotOcctFeature* findFeature(const std::string& featureId);
    const RobotOcctFeature* findFeature(const std::string& featureId) const;

    RobotOcctSketchFeature* addSketch(RobotOcctSketchPlaneKind planeKind);
    RobotOcctSketchFeature* addSketch(const RobotOcctSketchPlane& plane);
    RobotOcctImportBaseFeature* addImportBase(const TopoDS_Shape& shape);
    RobotOcctExtrudeFeature* addExtrudeBoss(const std::string& sketchFeatureId, double depth);
    RobotOcctExtrudeFeature* addExtrudeCut(const std::string& sketchFeatureId, double depth);
    RobotOcctRevolveFeature* addRevolveBoss(const std::string& sketchFeatureId, double angleDegrees);
    RobotOcctRevolveFeature* addRevolveCut(const std::string& sketchFeatureId, double angleDegrees);
    RobotOcctFilletFeature* addFillet(double radius, const std::vector<int>& edgeIndices = {});
    RobotOcctChamferFeature* addChamfer(double distance, const std::vector<int>& edgeIndices = {});

    bool removeFeature(const std::string& featureId);
    bool moveFeatureUp(const std::string& featureId);
    bool moveFeatureDown(const std::string& featureId);

    bool rebuild(std::string& errorMessage);
    const TopoDS_Shape& body() const { return body_; }

    static std::unique_ptr<RobotOcctPartDocument> createNew(const std::string& partId);
    static std::unique_ptr<RobotOcctPartDocument> createFromImport(
        const std::string& partId,
        const std::string& linkedModelId,
        const TopoDS_Shape& importedShape);

private:
    explicit RobotOcctPartDocument(std::string partId);

    std::string nextFeatureId();
    std::string nextFeatureName(RobotOcctFeatureKind kind) const;

    std::string partId_;
    std::string linkedModelId_;
    std::vector<std::unique_ptr<RobotOcctFeature>> features_;
    TopoDS_Shape body_;
    int featureCounter_ = 0;
};

#endif // _ROBOTOCC_PART_DOCUMENT_H_
