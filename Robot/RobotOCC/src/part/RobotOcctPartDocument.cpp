#include "part/RobotOcctPartDocument.h"

#include "part/RobotOcctModelingTypes.h"

#include <sstream>

#include <algorithm>

RobotOcctPartDocument::RobotOcctPartDocument(std::string partId)
    : partId_(std::move(partId))
{
}

std::unique_ptr<RobotOcctPartDocument> RobotOcctPartDocument::createNew(const std::string& partId)
{
    return std::unique_ptr<RobotOcctPartDocument>(new RobotOcctPartDocument(partId));
}

std::unique_ptr<RobotOcctPartDocument> RobotOcctPartDocument::createFromImport(
    const std::string& partId,
    const std::string& linkedModelId,
    const TopoDS_Shape& importedShape)
{
    auto document = createNew(partId);
    document->linkedModelId_ = linkedModelId;
    document->addImportBase(importedShape);
    return document;
}

std::string RobotOcctPartDocument::nextFeatureId()
{
    std::ostringstream stream;
    stream << "feat_" << (++featureCounter_);
    return stream.str();
}

std::string RobotOcctPartDocument::nextFeatureName(RobotOcctFeatureKind kind) const
{
    int count = 0;
    for (const auto& feature : features_)
    {
        if (feature && feature->kind() == kind)
        {
            ++count;
        }
    }

    std::ostringstream stream;
    stream << robotOcctFeatureKindLabel(kind);
    if (count > 0)
    {
        stream << count + 1;
    }
    return stream.str();
}

RobotOcctFeature* RobotOcctPartDocument::findFeature(const std::string& featureId)
{
    for (auto& feature : features_)
    {
        if (feature && feature->id() == featureId)
        {
            return feature.get();
        }
    }
    return nullptr;
}

const RobotOcctFeature* RobotOcctPartDocument::findFeature(const std::string& featureId) const
{
    for (const auto& feature : features_)
    {
        if (feature && feature->id() == featureId)
        {
            return feature.get();
        }
    }
    return nullptr;
}

RobotOcctSketchFeature* RobotOcctPartDocument::addSketch(RobotOcctSketchPlaneKind planeKind)
{
    return addSketch(RobotOcctSketchPlane::standardPlane(planeKind));
}

RobotOcctSketchFeature* RobotOcctPartDocument::addSketch(const RobotOcctSketchPlane& plane)
{
    auto feature = std::make_unique<RobotOcctSketchFeature>(
        nextFeatureId(),
        nextFeatureName(RobotOcctFeatureKind::Sketch));
    feature->sketch().setPlane(plane);
    RobotOcctSketchFeature* raw = feature.get();
    features_.push_back(std::move(feature));
    return raw;
}

RobotOcctImportBaseFeature* RobotOcctPartDocument::addImportBase(const TopoDS_Shape& shape)
{
    auto feature = std::make_unique<RobotOcctImportBaseFeature>(
        nextFeatureId(),
        nextFeatureName(RobotOcctFeatureKind::ImportBase),
        shape);
    RobotOcctImportBaseFeature* raw = feature.get();
    features_.push_back(std::move(feature));
    return raw;
}

RobotOcctExtrudeFeature* RobotOcctPartDocument::addExtrudeBoss(
    const std::string& sketchFeatureId,
    double depth)
{
    auto feature = std::make_unique<RobotOcctExtrudeFeature>(
        nextFeatureId(),
        nextFeatureName(RobotOcctFeatureKind::ExtrudeBoss),
        RobotOcctFeatureKind::ExtrudeBoss,
        sketchFeatureId);
    feature->setDepth(depth);
    RobotOcctExtrudeFeature* raw = feature.get();
    features_.push_back(std::move(feature));
    return raw;
}

RobotOcctExtrudeFeature* RobotOcctPartDocument::addExtrudeCut(
    const std::string& sketchFeatureId,
    double depth)
{
    auto feature = std::make_unique<RobotOcctExtrudeFeature>(
        nextFeatureId(),
        nextFeatureName(RobotOcctFeatureKind::ExtrudeCut),
        RobotOcctFeatureKind::ExtrudeCut,
        sketchFeatureId);
    feature->setDepth(depth);
    RobotOcctExtrudeFeature* raw = feature.get();
    features_.push_back(std::move(feature));
    return raw;
}

RobotOcctRevolveFeature* RobotOcctPartDocument::addRevolveBoss(
    const std::string& sketchFeatureId,
    double angleDegrees)
{
    auto feature = std::make_unique<RobotOcctRevolveFeature>(
        nextFeatureId(),
        nextFeatureName(RobotOcctFeatureKind::RevolveBoss),
        RobotOcctFeatureKind::RevolveBoss,
        sketchFeatureId);
    feature->setAngleDegrees(angleDegrees);
    RobotOcctRevolveFeature* raw = feature.get();
    features_.push_back(std::move(feature));
    return raw;
}

RobotOcctRevolveFeature* RobotOcctPartDocument::addRevolveCut(
    const std::string& sketchFeatureId,
    double angleDegrees)
{
    auto feature = std::make_unique<RobotOcctRevolveFeature>(
        nextFeatureId(),
        nextFeatureName(RobotOcctFeatureKind::RevolveCut),
        RobotOcctFeatureKind::RevolveCut,
        sketchFeatureId);
    feature->setAngleDegrees(angleDegrees);
    RobotOcctRevolveFeature* raw = feature.get();
    features_.push_back(std::move(feature));
    return raw;
}

RobotOcctFilletFeature* RobotOcctPartDocument::addFillet(
    double radius,
    const std::vector<int>& edgeIndices)
{
    auto feature = std::make_unique<RobotOcctFilletFeature>(
        nextFeatureId(),
        nextFeatureName(RobotOcctFeatureKind::Fillet),
        radius);
    feature->setEdgeIndices(edgeIndices);
    RobotOcctFilletFeature* raw = feature.get();
    features_.push_back(std::move(feature));
    return raw;
}

RobotOcctChamferFeature* RobotOcctPartDocument::addChamfer(
    double distance,
    const std::vector<int>& edgeIndices)
{
    auto feature = std::make_unique<RobotOcctChamferFeature>(
        nextFeatureId(),
        nextFeatureName(RobotOcctFeatureKind::Chamfer),
        distance);
    feature->setEdgeIndices(edgeIndices);
    RobotOcctChamferFeature* raw = feature.get();
    features_.push_back(std::move(feature));
    return raw;
}

bool RobotOcctPartDocument::removeFeature(const std::string& featureId)
{
    const auto it = std::find_if(
        features_.begin(),
        features_.end(),
        [&featureId](const std::unique_ptr<RobotOcctFeature>& feature) {
            return feature && feature->id() == featureId;
        });
    if (it == features_.end())
    {
        return false;
    }

    features_.erase(it);
    return true;
}

bool RobotOcctPartDocument::moveFeatureUp(const std::string& featureId)
{
    for (size_t index = 1; index < features_.size(); ++index)
    {
        if (features_[index] && features_[index]->id() == featureId)
        {
            std::swap(features_[index], features_[index - 1]);
            return true;
        }
    }
    return false;
}

bool RobotOcctPartDocument::moveFeatureDown(const std::string& featureId)
{
    for (size_t index = 0; index + 1 < features_.size(); ++index)
    {
        if (features_[index] && features_[index]->id() == featureId)
        {
            std::swap(features_[index], features_[index + 1]);
            return true;
        }
    }
    return false;
}

bool RobotOcctPartDocument::rebuild(std::string& errorMessage)
{
    errorMessage.clear();
    body_.Nullify();

    RobotOcctPartRebuildContext context;
    context.linkedModelId = linkedModelId_;

    for (const auto& feature : features_)
    {
        if (!feature)
        {
            continue;
        }

        if (!robotOcctApplyModelingFeature(*feature, features_, context, errorMessage))
        {
            return false;
        }
    }

    body_ = context.body;
    if (body_.IsNull())
    {
        bool hasSolidFeature = false;
        for (const auto& feature : features_)
        {
            if (!feature || feature->isSuppressed())
            {
                continue;
            }
            switch (feature->kind())
            {
            case RobotOcctFeatureKind::ImportBase:
            case RobotOcctFeatureKind::ExtrudeBoss:
            case RobotOcctFeatureKind::RevolveBoss:
                hasSolidFeature = true;
                break;
            default:
                break;
            }
            if (hasSolidFeature)
            {
                break;
            }
        }
        if (hasSolidFeature)
        {
            errorMessage = "零件重建结果为空";
            return false;
        }
    }
    return true;
}
