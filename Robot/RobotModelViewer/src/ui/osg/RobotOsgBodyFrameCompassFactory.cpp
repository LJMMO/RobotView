#include "ui/osg/RobotOsgBodyFrameCompassFactory.h"

#include <osg/Array>
#include <osg/ColorMask>
#include <osg/Depth>
#include <osg/Geode>
#include <osg/Geometry>
#include <osg/GL>
#include <osg/Material>
#include <osg/MatrixTransform>
#include <osg/Shape>
#include <osg/ShapeDrawable>

#include <algorithm>
#include <cmath>
#include <string>

namespace
{
constexpr int kBodyFrameCompassRenderBin = 1000;

const osg::Vec4 kAxisColorX(0.92f, 0.18f, 0.18f, 1.0f);
const osg::Vec4 kAxisColorY(0.22f, 0.86f, 0.28f, 1.0f);
const osg::Vec4 kAxisColorZ(0.22f, 0.48f, 0.95f, 1.0f);

void applyAlwaysOnTopState(osg::StateSet* stateSet)
{
    if (!stateSet)
    {
        return;
    }

    osg::ref_ptr<osg::Depth> depth = new osg::Depth;
    depth->setFunction(osg::Depth::ALWAYS);
    depth->setWriteMask(false);
    stateSet->setAttributeAndModes(
        depth,
        osg::StateAttribute::ON | osg::StateAttribute::OVERRIDE | osg::StateAttribute::PROTECTED);
    stateSet->setMode(
        GL_DEPTH_TEST,
        osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE | osg::StateAttribute::PROTECTED);
    stateSet->setMode(
        GL_LIGHTING,
        osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE | osg::StateAttribute::PROTECTED);
    stateSet->setRenderBinDetails(kBodyFrameCompassRenderBin, "RenderBin");
}

void applySolidColorState(osg::StateSet* stateSet, const osg::Vec4& color)
{
    if (!stateSet)
    {
        return;
    }

    applyAlwaysOnTopState(stateSet);
    stateSet->setMode(GL_BLEND, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);

    osg::ref_ptr<osg::Material> material = new osg::Material;
    material->setColorMode(osg::Material::OFF);
    material->setAmbient(osg::Material::FRONT_AND_BACK, color);
    material->setDiffuse(osg::Material::FRONT_AND_BACK, color);
    material->setEmission(
        osg::Material::FRONT_AND_BACK,
        osg::Vec4(color.x() * 0.35f, color.y() * 0.35f, color.z() * 0.35f, 1.0f));
    stateSet->setAttribute(
        material,
        osg::StateAttribute::ON | osg::StateAttribute::OVERRIDE | osg::StateAttribute::PROTECTED);
}

void applyPickOnlyState(osg::StateSet* stateSet)
{
    if (!stateSet)
    {
        return;
    }

    applyAlwaysOnTopState(stateSet);
    osg::ref_ptr<osg::ColorMask> colorMask = new osg::ColorMask(false, false, false, false);
    stateSet->setAttributeAndModes(
        colorMask,
        osg::StateAttribute::ON | osg::StateAttribute::OVERRIDE | osg::StateAttribute::PROTECTED);
}

osg::ref_ptr<osg::ShapeDrawable> createColoredDrawable(
    osg::Shape* shape,
    const osg::Vec4& color,
    osg::TessellationHints* hints)
{
    osg::ref_ptr<osg::ShapeDrawable> drawable = new osg::ShapeDrawable(shape, hints);
    drawable->setColor(color);
    return drawable;
}

osg::ref_ptr<osg::MatrixTransform> createAxisArrow(
    const char* name,
    const osg::Vec3& direction,
    const osg::Vec4& color,
    float axisLength,
    osg::TessellationHints* hints)
{
    const float shaftLength = axisLength * 0.74f;
    const float headLength = axisLength * 0.26f;
    const float shaftRadius = axisLength * 0.04f;
    const float headRadius = shaftRadius * 2.1f;

    osg::ref_ptr<osg::Geode> geode = new osg::Geode;
    geode->addDrawable(createColoredDrawable(
        new osg::Cylinder(osg::Vec3(0.0f, 0.0f, shaftLength * 0.5f), shaftRadius, shaftLength),
        color,
        hints));
    geode->addDrawable(createColoredDrawable(
        new osg::Cone(
            osg::Vec3(0.0f, 0.0f, shaftLength + headLength * 0.75f),
            headRadius,
            headLength),
        color,
        hints));

    const float pickRadius = axisLength * 0.09f;
    osg::ref_ptr<osg::ShapeDrawable> pickProxy = createColoredDrawable(
        new osg::Cylinder(osg::Vec3(0.0f, 0.0f, axisLength * 0.5f), pickRadius, axisLength),
        color,
        hints);
    applyPickOnlyState(pickProxy->getOrCreateStateSet());
    geode->addDrawable(pickProxy);

    osg::Matrix rotation = osg::Matrix::identity();
    if (direction.x() > 0.5f)
    {
        rotation = osg::Matrix::rotate(osg::PI_2, osg::Vec3(0.0f, 1.0f, 0.0f));
    }
    else if (direction.y() > 0.5f)
    {
        rotation = osg::Matrix::rotate(-osg::PI_2, osg::Vec3(1.0f, 0.0f, 0.0f));
    }

    osg::ref_ptr<osg::MatrixTransform> transform = new osg::MatrixTransform;
    transform->setName(name);
    transform->setMatrix(rotation);
    transform->addChild(geode);
    applySolidColorState(transform->getOrCreateStateSet(), color);
    return transform;
}

osg::ref_ptr<osg::Geometry> createTorusGeometry(
    float majorRadius,
    float minorRadius,
    int majorSegments,
    int tubeSegments)
{
    osg::ref_ptr<osg::Vec3Array> vertices = new osg::Vec3Array;
    osg::ref_ptr<osg::DrawElementsUInt> indices = new osg::DrawElementsUInt(GL_TRIANGLES);

    for (int i = 0; i <= majorSegments; ++i)
    {
        const float u = static_cast<float>(i) * osg::PI * 2.0f / static_cast<float>(majorSegments);
        const float cosU = std::cos(u);
        const float sinU = std::sin(u);

        for (int j = 0; j <= tubeSegments; ++j)
        {
            const float v = static_cast<float>(j) * osg::PI * 2.0f / static_cast<float>(tubeSegments);
            const float cosV = std::cos(v);
            const float sinV = std::sin(v);
            const float ringRadius = majorRadius + minorRadius * cosV;
            vertices->push_back(osg::Vec3(
                ringRadius * cosU,
                ringRadius * sinU,
                minorRadius * sinV));
        }
    }

    const int rowSize = tubeSegments + 1;
    for (int i = 0; i < majorSegments; ++i)
    {
        for (int j = 0; j < tubeSegments; ++j)
        {
            const unsigned int i0 = static_cast<unsigned int>(i * rowSize + j);
            const unsigned int i1 = i0 + 1u;
            const unsigned int i2 = static_cast<unsigned int>((i + 1) * rowSize + j);
            const unsigned int i3 = i2 + 1u;

            indices->push_back(i0);
            indices->push_back(i2);
            indices->push_back(i1);
            indices->push_back(i1);
            indices->push_back(i2);
            indices->push_back(i3);
        }
    }

    osg::ref_ptr<osg::Geometry> geometry = new osg::Geometry;
    geometry->setVertexArray(vertices);
    geometry->addPrimitiveSet(indices);
    geometry->setUseDisplayList(false);
    geometry->setUseVertexBufferObjects(true);
    return geometry;
}

osg::ref_ptr<osg::MatrixTransform> createRotationRing(
    const char* name,
    float radius,
    const osg::Vec4& color,
    const osg::Matrix& orientation)
{
    const float tubeRadius = radius * 0.045f;
    const float pickTubeRadius = radius * 0.12f;

    osg::ref_ptr<osg::Geode> geode = new osg::Geode;

    osg::ref_ptr<osg::Geometry> visual = createTorusGeometry(radius, tubeRadius, 48, 10);
    osg::ref_ptr<osg::Vec4Array> colors = new osg::Vec4Array;
    colors->push_back(color);
    visual->setColorArray(colors, osg::Array::BIND_OVERALL);
    geode->addDrawable(visual);

    osg::ref_ptr<osg::Geometry> pickGeom = createTorusGeometry(radius, pickTubeRadius, 32, 6);
    osg::ref_ptr<osg::Vec4Array> pickColors = new osg::Vec4Array;
    pickColors->push_back(osg::Vec4(1.0f, 1.0f, 1.0f, 1.0f));
    pickGeom->setColorArray(pickColors, osg::Array::BIND_OVERALL);
    applyPickOnlyState(pickGeom->getOrCreateStateSet());
    geode->addDrawable(pickGeom);

    osg::ref_ptr<osg::MatrixTransform> transform = new osg::MatrixTransform;
    transform->setName(name);
    transform->setMatrix(orientation);
    transform->addChild(geode);
    applySolidColorState(transform->getOrCreateStateSet(), color);
    return transform;
}
} // namespace

float robotBodyFrameCompassAxisLengthFromBounds(const osg::BoundingBox& bounds)
{
    if (!bounds.valid())
    {
        return 80.0f;
    }

    const float diagonal = bounds.radius() * 2.0f;
    const float axisLength = diagonal * 0.22f;
    return std::clamp(axisLength, 40.0f, 220.0f);
}

namespace
{
    osg::ref_ptr<osg::Group> createCompassGroup(
        float axisLengthMm,
        const char* rootName,
        const char* axisXName,
        const char* axisYName,
        const char* axisZName,
        const char* ringXName,
        const char* ringYName,
        const char* ringZName,
        const osg::Vec4& hubColor)
    {
        const float axisLength = std::max(axisLengthMm, 1.0f);
        const float ringRadius = axisLength * 0.55f;

        osg::ref_ptr<osg::TessellationHints> hints = new osg::TessellationHints;
        hints->setDetailRatio(0.55f);

        osg::ref_ptr<osg::Group> group = new osg::Group;
        group->setName(rootName);
        group->setNodeMask(0xffffffffu);
        applyAlwaysOnTopState(group->getOrCreateStateSet());

        osg::ref_ptr<osg::Geode> hub = new osg::Geode;
        hub->addDrawable(createColoredDrawable(
            new osg::Sphere(osg::Vec3(0.0f, 0.0f, 0.0f), axisLength * 0.09f),
            hubColor,
            hints.get()));
        applySolidColorState(hub->getOrCreateStateSet(), hubColor);
        group->addChild(hub);

        group->addChild(createAxisArrow(
            axisXName, osg::Vec3(1.0f, 0.0f, 0.0f), kAxisColorX, axisLength, hints.get()));
        group->addChild(createAxisArrow(
            axisYName, osg::Vec3(0.0f, 1.0f, 0.0f), kAxisColorY, axisLength, hints.get()));
        group->addChild(createAxisArrow(
            axisZName, osg::Vec3(0.0f, 0.0f, 1.0f), kAxisColorZ, axisLength, hints.get()));

        group->addChild(createRotationRing(
            ringXName,
            ringRadius,
            kAxisColorX,
            osg::Matrix::rotate(osg::PI_2, osg::Vec3(0.0f, 1.0f, 0.0f))));
        group->addChild(createRotationRing(
            ringYName,
            ringRadius,
            kAxisColorY,
            osg::Matrix::rotate(-osg::PI_2, osg::Vec3(1.0f, 0.0f, 0.0f))));
        group->addChild(createRotationRing(
            ringZName, ringRadius, kAxisColorZ, osg::Matrix::identity()));

        return group;
    }

    RobotBodyFrameCompassPart compassPartFromNames(
        const osg::NodePath& nodePath,
        const char* axisX,
        const char* axisY,
        const char* axisZ,
        const char* ringX,
        const char* ringY,
        const char* ringZ)
    {
        for (auto it = nodePath.rbegin(); it != nodePath.rend(); ++it)
        {
            const osg::Node* node = *it;
            if (!node)
            {
                continue;
            }
            const std::string& name = node->getName();
            if (name == axisX)
            {
                return RobotBodyFrameCompassPart::AxisX;
            }
            if (name == axisY)
            {
                return RobotBodyFrameCompassPart::AxisY;
            }
            if (name == axisZ)
            {
                return RobotBodyFrameCompassPart::AxisZ;
            }
            if (name == ringX)
            {
                return RobotBodyFrameCompassPart::RingX;
            }
            if (name == ringY)
            {
                return RobotBodyFrameCompassPart::RingY;
            }
            if (name == ringZ)
            {
                return RobotBodyFrameCompassPart::RingZ;
            }
        }
        return RobotBodyFrameCompassPart::None;
    }
}

osg::ref_ptr<osg::Group> createBodyFrameCompass(float axisLengthMm)
{
    return createCompassGroup(
        axisLengthMm,
        kRobotBodyFrameCompassNodeName,
        kRobotBodyFrameCompassAxisXName,
        kRobotBodyFrameCompassAxisYName,
        kRobotBodyFrameCompassAxisZName,
        kRobotBodyFrameCompassRingXName,
        kRobotBodyFrameCompassRingYName,
        kRobotBodyFrameCompassRingZName,
        osg::Vec4(0.90f, 0.92f, 0.96f, 1.0f));
}

osg::ref_ptr<osg::Group> createEndEffectorCompass(float axisLengthMm)
{
    // 琥珀色中心球，标识“末端执行器”罗盘。
    return createCompassGroup(
        axisLengthMm,
        kRobotEeCompassNodeName,
        kRobotEeCompassAxisXName,
        kRobotEeCompassAxisYName,
        kRobotEeCompassAxisZName,
        kRobotEeCompassRingXName,
        kRobotEeCompassRingYName,
        kRobotEeCompassRingZName,
        osg::Vec4(1.0f, 0.72f, 0.18f, 1.0f));
}

void detachBodyFrameCompass(osg::Group* parent)
{
    if (!parent)
    {
        return;
    }

    for (int i = static_cast<int>(parent->getNumChildren()) - 1; i >= 0; --i)
    {
        osg::Node* child = parent->getChild(static_cast<unsigned int>(i));
        if (child && child->getName() == kRobotBodyFrameCompassNodeName)
        {
            parent->removeChild(static_cast<unsigned int>(i));
        }
    }
}

osg::Group* findBodyFrameCompass(osg::Group* parent)
{
    if (!parent)
    {
        return nullptr;
    }

    for (unsigned int i = 0; i < parent->getNumChildren(); ++i)
    {
        osg::Node* child = parent->getChild(i);
        if (child && child->getName() == kRobotBodyFrameCompassNodeName)
        {
            return child->asGroup();
        }
    }
    return nullptr;
}

bool isBodyFrameCompassNode(const osg::Node* node)
{
    if (!node)
    {
        return false;
    }

    const std::string& name = node->getName();
    return name == kRobotBodyFrameCompassNodeName ||
        name == kRobotBodyFrameCompassAxisXName ||
        name == kRobotBodyFrameCompassAxisYName ||
        name == kRobotBodyFrameCompassAxisZName ||
        name == kRobotBodyFrameCompassRingXName ||
        name == kRobotBodyFrameCompassRingYName ||
        name == kRobotBodyFrameCompassRingZName;
}

bool isEndEffectorCompassNode(const osg::Node* node)
{
    if (!node)
    {
        return false;
    }

    const std::string& name = node->getName();
    return name == kRobotEeCompassNodeName ||
        name == kRobotEeCompassAxisXName ||
        name == kRobotEeCompassAxisYName ||
        name == kRobotEeCompassAxisZName ||
        name == kRobotEeCompassRingXName ||
        name == kRobotEeCompassRingYName ||
        name == kRobotEeCompassRingZName;
}

bool isBodyFrameCompassRotationPart(RobotBodyFrameCompassPart part)
{
    return part == RobotBodyFrameCompassPart::RingX ||
        part == RobotBodyFrameCompassPart::RingY ||
        part == RobotBodyFrameCompassPart::RingZ;
}

int bodyFrameCompassRotationAxisIndex(RobotBodyFrameCompassPart part)
{
    switch (part)
    {
    case RobotBodyFrameCompassPart::RingX:
        return 0;
    case RobotBodyFrameCompassPart::RingY:
        return 1;
    case RobotBodyFrameCompassPart::RingZ:
        return 2;
    default:
        return -1;
    }
}

RobotBodyFrameCompassPart robotBodyFrameCompassPartFromNodePath(const osg::NodePath& nodePath)
{
    return compassPartFromNames(
        nodePath,
        kRobotBodyFrameCompassAxisXName,
        kRobotBodyFrameCompassAxisYName,
        kRobotBodyFrameCompassAxisZName,
        kRobotBodyFrameCompassRingXName,
        kRobotBodyFrameCompassRingYName,
        kRobotBodyFrameCompassRingZName);
}

RobotBodyFrameCompassPart robotEeCompassPartFromNodePath(const osg::NodePath& nodePath)
{
    return compassPartFromNames(
        nodePath,
        kRobotEeCompassAxisXName,
        kRobotEeCompassAxisYName,
        kRobotEeCompassAxisZName,
        kRobotEeCompassRingXName,
        kRobotEeCompassRingYName,
        kRobotEeCompassRingZName);
}

void attachBodyFrameCompass(osg::Group* parent, float axisLengthMm)
{
    if (!parent)
    {
        return;
    }

    detachBodyFrameCompass(parent);
    parent->addChild(createBodyFrameCompass(axisLengthMm));
}
