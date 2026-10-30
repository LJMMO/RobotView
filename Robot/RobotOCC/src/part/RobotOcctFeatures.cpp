#include "part/RobotOcctFeatures.h"

#include "part/RobotOcctEdgePicker.h"

#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <TopAbs.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax1.hxx>
#include <gp_Ax3.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

#include <algorithm>

namespace
{
    TopoDS_Shape makePrismFromSketch(
        const RobotOcctSketchFeature& sketchFeature,
        double depth,
        RobotOcctExtrudeDirection direction,
        std::string& errorMessage)
    {
        TopoDS_Wire wire;
        if (!sketchFeature.sketch().buildPlanarWire(wire, errorMessage))
        {
            return TopoDS_Shape();
        }

        BRepBuilderAPI_MakeFace faceMaker(wire);
        if (!faceMaker.IsDone())
        {
            errorMessage = "无法从草图创建面";
            return TopoDS_Shape();
        }

        const gp_Ax3 placement = sketchFeature.sketch().plane().resolvePlacement();
        gp_Vec extrudeVector(placement.Direction());
        if (direction == RobotOcctExtrudeDirection::Reverse)
        {
            extrudeVector.Reverse();
        }
        else if (direction == RobotOcctExtrudeDirection::MidPlane)
        {
            extrudeVector *= depth * 0.5;
            BRepPrimAPI_MakePrism prismForward(faceMaker.Face(), extrudeVector);
            if (!prismForward.IsDone())
            {
                errorMessage = "拉伸失败";
                return TopoDS_Shape();
            }
            extrudeVector.Reverse();
            extrudeVector *= depth;
            BRepPrimAPI_MakePrism prismBackward(faceMaker.Face(), extrudeVector);
            if (!prismBackward.IsDone())
            {
                errorMessage = "拉伸失败";
                return TopoDS_Shape();
            }
            BRepAlgoAPI_Fuse fuse(prismForward.Shape(), prismBackward.Shape());
            fuse.Build();
            if (!fuse.IsDone())
            {
                errorMessage = "双向拉伸合并失败";
                return TopoDS_Shape();
            }
            return fuse.Shape();
        }
        extrudeVector *= depth;

        BRepPrimAPI_MakePrism prismMaker(faceMaker.Face(), extrudeVector);
        if (!prismMaker.IsDone())
        {
            errorMessage = "拉伸失败";
            return TopoDS_Shape();
        }
        return prismMaker.Shape();
    }

    TopoDS_Shape makeRevolveFromSketch(
        const RobotOcctSketchFeature& sketchFeature,
        double angleDegrees,
        std::string& errorMessage)
    {
        TopoDS_Wire wire;
        if (!sketchFeature.sketch().buildPlanarWire(wire, errorMessage))
        {
            return TopoDS_Shape();
        }

        BRepBuilderAPI_MakeFace faceMaker(wire);
        if (!faceMaker.IsDone())
        {
            errorMessage = "无法从草图创建面";
            return TopoDS_Shape();
        }

        const gp_Ax3 placement = sketchFeature.sketch().plane().resolvePlacement();
        const gp_Ax1 axis(placement.Location(), placement.XDirection());
        const double angleRadians = angleDegrees * 3.14159265358979323846 / 180.0;

        BRepPrimAPI_MakeRevol revolveMaker(faceMaker.Face(), axis, angleRadians);
        if (!revolveMaker.IsDone())
        {
            errorMessage = "旋转失败";
            return TopoDS_Shape();
        }
        return revolveMaker.Shape();
    }

    bool fuseOrSetBody(TopoDS_Shape& body, const TopoDS_Shape& tool, std::string& errorMessage)
    {
        if (tool.IsNull())
        {
            errorMessage = "特征结果为空";
            return false;
        }

        if (body.IsNull())
        {
            body = tool;
            return true;
        }

        BRepAlgoAPI_Fuse fuse(body, tool);
        fuse.SetFuzzyValue(1.0e-6);
        fuse.Build();
        if (!fuse.IsDone())
        {
            errorMessage = "布尔合并失败";
            return false;
        }
        body = fuse.Shape();
        return true;
    }

    bool cutBody(TopoDS_Shape& body, const TopoDS_Shape& tool, std::string& errorMessage)
    {
        if (body.IsNull() || tool.IsNull())
        {
            errorMessage = "切除目标或工具体无效";
            return false;
        }

        BRepAlgoAPI_Cut cut(body, tool);
        cut.SetFuzzyValue(1.0e-6);
        cut.Build();
        if (!cut.IsDone())
        {
            errorMessage = "布尔切除失败";
            return false;
        }
        body = cut.Shape();
        return true;
    }

    bool applyFillet(
        TopoDS_Shape& body,
        double radius,
        const std::vector<int>& edgeIndices,
        std::string& errorMessage)
    {
        if (body.IsNull() || radius <= 1.0e-9)
        {
            errorMessage = "倒圆角目标无效";
            return false;
        }

        BRepFilletAPI_MakeFillet filletMaker(body);
        if (edgeIndices.empty())
        {
            for (TopExp_Explorer explorer(body, TopAbs_EDGE); explorer.More(); explorer.Next())
            {
                filletMaker.Add(radius, TopoDS::Edge(explorer.Current()));
            }
        }
        else
        {
            for (int index : edgeIndices)
            {
                const TopoDS_Edge edge = RobotOcctEdgePicker::edgeByIndex(body, index);
                if (!edge.IsNull())
                {
                    filletMaker.Add(radius, edge);
                }
            }
        }

        if (!filletMaker.IsDone())
        {
            errorMessage = "倒圆角失败";
            return false;
        }
        body = filletMaker.Shape();
        return true;
    }

    bool applyChamfer(
        TopoDS_Shape& body,
        double distance,
        const std::vector<int>& edgeIndices,
        std::string& errorMessage)
    {
        if (body.IsNull() || distance <= 1.0e-9)
        {
            errorMessage = "倒角目标无效";
            return false;
        }

        BRepFilletAPI_MakeChamfer chamferMaker(body);
        if (edgeIndices.empty())
        {
            for (TopExp_Explorer explorer(body, TopAbs_EDGE); explorer.More(); explorer.Next())
            {
                chamferMaker.Add(distance, TopoDS::Edge(explorer.Current()));
            }
        }
        else
        {
            for (int index : edgeIndices)
            {
                const TopoDS_Edge edge = RobotOcctEdgePicker::edgeByIndex(body, index);
                if (!edge.IsNull())
                {
                    chamferMaker.Add(distance, edge);
                }
            }
        }

        if (!chamferMaker.IsDone())
        {
            errorMessage = "倒角失败";
            return false;
        }
        body = chamferMaker.Shape();
        return true;
    }
}

const RobotOcctSketchFeature* findSketchFeature(
    const std::vector<std::unique_ptr<RobotOcctFeature>>& features,
    const std::string& featureId)
{
    for (const auto& feature : features)
    {
        if (feature && feature->id() == featureId &&
            feature->kind() == RobotOcctFeatureKind::Sketch)
        {
            return dynamic_cast<const RobotOcctSketchFeature*>(feature.get());
        }
    }
    return nullptr;
}

bool robotOcctApplyModelingFeature(
    const RobotOcctFeature& feature,
    const std::vector<std::unique_ptr<RobotOcctFeature>>& allFeatures,
    RobotOcctPartRebuildContext& context,
    std::string& errorMessage)
{
    errorMessage.clear();
    if (feature.isSuppressed())
    {
        return true;
    }

    switch (feature.kind())
    {
    case RobotOcctFeatureKind::ImportBase:
    {
        const auto* importFeature = dynamic_cast<const RobotOcctImportBaseFeature*>(&feature);
        if (!importFeature || importFeature->baseShape().IsNull())
        {
            errorMessage = "导入基体无效";
            return false;
        }
        context.body = importFeature->baseShape();
        return true;
    }
    case RobotOcctFeatureKind::Sketch:
        return true;
    case RobotOcctFeatureKind::ExtrudeBoss:
    case RobotOcctFeatureKind::ExtrudeCut:
    {
        const auto* extrudeFeature = dynamic_cast<const RobotOcctExtrudeFeature*>(&feature);
        if (!extrudeFeature)
        {
            errorMessage = "拉伸特征无效";
            return false;
        }

        const RobotOcctSketchFeature* sketchFeature =
            findSketchFeature(allFeatures, extrudeFeature->sketchFeatureId());
        if (!sketchFeature)
        {
            errorMessage = "未找到引用的草图特征";
            return false;
        }

        const TopoDS_Shape prism = makePrismFromSketch(
            *sketchFeature,
            extrudeFeature->depth(),
            extrudeFeature->direction(),
            errorMessage);
        if (prism.IsNull())
        {
            return false;
        }

        if (feature.kind() == RobotOcctFeatureKind::ExtrudeBoss)
        {
            return fuseOrSetBody(context.body, prism, errorMessage);
        }
        return cutBody(context.body, prism, errorMessage);
    }
    case RobotOcctFeatureKind::RevolveBoss:
    case RobotOcctFeatureKind::RevolveCut:
    {
        const auto* revolveFeature = dynamic_cast<const RobotOcctRevolveFeature*>(&feature);
        if (!revolveFeature)
        {
            errorMessage = "旋转特征无效";
            return false;
        }

        const RobotOcctSketchFeature* sketchFeature =
            findSketchFeature(allFeatures, revolveFeature->sketchFeatureId());
        if (!sketchFeature)
        {
            errorMessage = "未找到引用的草图特征";
            return false;
        }

        const TopoDS_Shape revolved = makeRevolveFromSketch(
            *sketchFeature,
            revolveFeature->angleDegrees(),
            errorMessage);
        if (revolved.IsNull())
        {
            return false;
        }

        if (feature.kind() == RobotOcctFeatureKind::RevolveBoss)
        {
            return fuseOrSetBody(context.body, revolved, errorMessage);
        }
        return cutBody(context.body, revolved, errorMessage);
    }
    case RobotOcctFeatureKind::Fillet:
    {
        const auto* filletFeature = dynamic_cast<const RobotOcctFilletFeature*>(&feature);
        if (!filletFeature)
        {
            errorMessage = "倒圆角特征无效";
            return false;
        }
        return applyFillet(context.body, filletFeature->radius(), filletFeature->edgeIndices(), errorMessage);
    }
    case RobotOcctFeatureKind::Chamfer:
    {
        const auto* chamferFeature = dynamic_cast<const RobotOcctChamferFeature*>(&feature);
        if (!chamferFeature)
        {
            errorMessage = "倒角特征无效";
            return false;
        }
        return applyChamfer(context.body, chamferFeature->distance(), chamferFeature->edgeIndices(), errorMessage);
    }
    default:
        errorMessage = "未知特征类型";
        return false;
    }
}

RobotOcctImportBaseFeature::RobotOcctImportBaseFeature(
    std::string id,
    std::string name,
    TopoDS_Shape baseShape)
    : RobotOcctFeature(std::move(id), std::move(name), RobotOcctFeatureKind::ImportBase)
    , baseShape_(std::move(baseShape))
{
}

std::unique_ptr<RobotOcctFeature> RobotOcctImportBaseFeature::clone() const
{
    return std::make_unique<RobotOcctImportBaseFeature>(id_, name_, baseShape_);
}

bool RobotOcctImportBaseFeature::rebuild(
    RobotOcctPartRebuildContext& context,
    std::string& errorMessage) const
{
    return robotOcctApplyModelingFeature(*this, {}, context, errorMessage);
}

RobotOcctSketchFeature::RobotOcctSketchFeature(std::string id, std::string name)
    : RobotOcctFeature(std::move(id), std::move(name), RobotOcctFeatureKind::Sketch)
{
}

std::unique_ptr<RobotOcctFeature> RobotOcctSketchFeature::clone() const
{
    auto copy = std::make_unique<RobotOcctSketchFeature>(id_, name_);
    copy->sketch_ = sketch_;
    copy->setSuppressed(isSuppressed());
    return copy;
}

bool RobotOcctSketchFeature::rebuild(
    RobotOcctPartRebuildContext& context,
    std::string& errorMessage) const
{
    return robotOcctApplyModelingFeature(*this, {}, context, errorMessage);
}

RobotOcctExtrudeFeature::RobotOcctExtrudeFeature(
    std::string id,
    std::string name,
    RobotOcctFeatureKind kind,
    std::string sketchFeatureId)
    : RobotOcctFeature(std::move(id), std::move(name), kind)
    , sketchFeatureId_(std::move(sketchFeatureId))
{
}

std::unique_ptr<RobotOcctFeature> RobotOcctExtrudeFeature::clone() const
{
    auto copy = std::make_unique<RobotOcctExtrudeFeature>(id_, name_, kind_, sketchFeatureId_);
    copy->depth_ = depth_;
    copy->direction_ = direction_;
    copy->setSuppressed(isSuppressed());
    return copy;
}

bool RobotOcctExtrudeFeature::rebuild(
    RobotOcctPartRebuildContext& /*context*/,
    std::string& /*errorMessage*/) const
{
    return true;
}

RobotOcctRevolveFeature::RobotOcctRevolveFeature(
    std::string id,
    std::string name,
    RobotOcctFeatureKind kind,
    std::string sketchFeatureId)
    : RobotOcctFeature(std::move(id), std::move(name), kind)
    , sketchFeatureId_(std::move(sketchFeatureId))
{
}

std::unique_ptr<RobotOcctFeature> RobotOcctRevolveFeature::clone() const
{
    auto copy = std::make_unique<RobotOcctRevolveFeature>(id_, name_, kind_, sketchFeatureId_);
    copy->angleDegrees_ = angleDegrees_;
    copy->setSuppressed(isSuppressed());
    return copy;
}

bool RobotOcctRevolveFeature::rebuild(
    RobotOcctPartRebuildContext& /*context*/,
    std::string& /*errorMessage*/) const
{
    return true;
}

RobotOcctFilletFeature::RobotOcctFilletFeature(std::string id, std::string name, double radius)
    : RobotOcctFeature(std::move(id), std::move(name), RobotOcctFeatureKind::Fillet)
    , radius_(radius)
{
}

std::unique_ptr<RobotOcctFeature> RobotOcctFilletFeature::clone() const
{
    auto copy = std::make_unique<RobotOcctFilletFeature>(id_, name_, radius_);
    copy->edgeIndices_ = edgeIndices_;
    copy->setSuppressed(isSuppressed());
    return copy;
}

bool RobotOcctFilletFeature::rebuild(
    RobotOcctPartRebuildContext& /*context*/,
    std::string& /*errorMessage*/) const
{
    return true;
}

RobotOcctChamferFeature::RobotOcctChamferFeature(std::string id, std::string name, double distance)
    : RobotOcctFeature(std::move(id), std::move(name), RobotOcctFeatureKind::Chamfer)
    , distance_(distance)
{
}

std::unique_ptr<RobotOcctFeature> RobotOcctChamferFeature::clone() const
{
    auto copy = std::make_unique<RobotOcctChamferFeature>(id_, name_, distance_);
    copy->edgeIndices_ = edgeIndices_;
    copy->setSuppressed(isSuppressed());
    return copy;
}

void RobotOcctFilletFeature::addEdgeIndex(int index)
{
    if (index <= 0)
    {
        return;
    }
    if (std::find(edgeIndices_.begin(), edgeIndices_.end(), index) == edgeIndices_.end())
    {
        edgeIndices_.push_back(index);
    }
}

void RobotOcctChamferFeature::addEdgeIndex(int index)
{
    if (index <= 0)
    {
        return;
    }
    if (std::find(edgeIndices_.begin(), edgeIndices_.end(), index) == edgeIndices_.end())
    {
        edgeIndices_.push_back(index);
    }
}

bool RobotOcctChamferFeature::rebuild(
    RobotOcctPartRebuildContext& /*context*/,
    std::string& /*errorMessage*/) const
{
    return true;
}
