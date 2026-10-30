#include "ui/osg/RobotOsgWorldFloorGridFactory.h"

#include <osg/Array>
#include <osg/Geode>
#include <osg/Geometry>
#include <osg/GL>
#include <osg/LineWidth>
#include <osg/Material>

#include <algorithm>
#include <cmath>

namespace
{
void applyGridState(osg::StateSet* stateSet, const osg::Vec4& color, float lineWidth)
{
    if (!stateSet)
    {
        return;
    }

    stateSet->setMode(GL_LIGHTING, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
    stateSet->setMode(GL_BLEND, osg::StateAttribute::OFF);
    stateSet->setMode(GL_DEPTH_TEST, osg::StateAttribute::ON);

    osg::ref_ptr<osg::LineWidth> width = new osg::LineWidth(lineWidth);
    stateSet->setAttributeAndModes(width, osg::StateAttribute::ON);

    osg::ref_ptr<osg::Material> material = new osg::Material;
    material->setColorMode(osg::Material::OFF);
    material->setAmbient(osg::Material::FRONT_AND_BACK, color);
    material->setDiffuse(osg::Material::FRONT_AND_BACK, color);
    material->setEmission(osg::Material::FRONT_AND_BACK, color * 0.15f);
    stateSet->setAttribute(material, osg::StateAttribute::ON | osg::StateAttribute::OVERRIDE);
}

osg::ref_ptr<osg::Geometry> createLineGeometry(
    const osg::ref_ptr<osg::Vec3Array>& vertices,
    const osg::Vec4& color,
    float lineWidth)
{
    osg::ref_ptr<osg::Geometry> geometry = new osg::Geometry;
    geometry->setVertexArray(vertices.get());
    geometry->addPrimitiveSet(new osg::DrawArrays(GL_LINES, 0, static_cast<int>(vertices->size())));
    geometry->setUseDisplayList(false);
    geometry->setUseVertexBufferObjects(true);

    osg::ref_ptr<osg::Vec4Array> colors = new osg::Vec4Array;
    colors->push_back(color);
    geometry->setColorArray(colors, osg::Array::BIND_OVERALL);
    applyGridState(geometry->getOrCreateStateSet(), color, lineWidth);
    return geometry;
}

osg::ref_ptr<osg::Geode> buildFloorGridGeode(const RobotWorldFloorGridParams& params)
{
    RobotWorldFloorGridParams normalized = params;
    normalized.normalize();

    const double cell = normalized.cellSizeMm;
    const double minX = normalized.boundMinX;
    const double maxX = normalized.boundMaxX;
    const double minY = normalized.boundMinY;
    const double maxY = normalized.boundMaxY;
    constexpr double z = 0.0;

    osg::ref_ptr<osg::Vec3Array> minorVertices = new osg::Vec3Array;
    osg::ref_ptr<osg::Vec3Array> majorVertices = new osg::Vec3Array;
    osg::ref_ptr<osg::Vec3Array> axisVertices = new osg::Vec3Array;

    const int countX = normalized.cellCountX();
    const int countY = normalized.cellCountY();

    for (int i = 0; i <= countX; ++i)
    {
        const double x = minX + static_cast<double>(i) * cell;
        if (x > maxX + 1e-6)
        {
            break;
        }
        const bool onAxis = std::abs(x) < 1e-6;
        const bool major = (i % 5 == 0);
        osg::ref_ptr<osg::Vec3Array>& target = onAxis ? axisVertices : (major ? majorVertices : minorVertices);
        target->push_back(osg::Vec3(static_cast<float>(x), static_cast<float>(minY), static_cast<float>(z)));
        target->push_back(osg::Vec3(static_cast<float>(x), static_cast<float>(maxY), static_cast<float>(z)));
    }

    for (int j = 0; j <= countY; ++j)
    {
        const double y = minY + static_cast<double>(j) * cell;
        if (y > maxY + 1e-6)
        {
            break;
        }
        const bool onAxis = std::abs(y) < 1e-6;
        const bool major = (j % 5 == 0);
        osg::ref_ptr<osg::Vec3Array>& target = onAxis ? axisVertices : (major ? majorVertices : minorVertices);
        target->push_back(osg::Vec3(static_cast<float>(minX), static_cast<float>(y), static_cast<float>(z)));
        target->push_back(osg::Vec3(static_cast<float>(maxX), static_cast<float>(y), static_cast<float>(z)));
    }

    // 保证边界线存在
    auto appendBoundary = [&](osg::Vec3Array& target, float x0, float y0, float x1, float y1) {
        target.push_back(osg::Vec3(x0, y0, static_cast<float>(z)));
        target.push_back(osg::Vec3(x1, y1, static_cast<float>(z)));
    };
    appendBoundary(*majorVertices, static_cast<float>(minX), static_cast<float>(minY), static_cast<float>(minX), static_cast<float>(maxY));
    appendBoundary(*majorVertices, static_cast<float>(maxX), static_cast<float>(minY), static_cast<float>(maxX), static_cast<float>(maxY));
    appendBoundary(*majorVertices, static_cast<float>(minX), static_cast<float>(minY), static_cast<float>(maxX), static_cast<float>(minY));
    appendBoundary(*majorVertices, static_cast<float>(minX), static_cast<float>(maxY), static_cast<float>(maxX), static_cast<float>(maxY));

    osg::ref_ptr<osg::Geode> geode = new osg::Geode;
    geode->setName(kRobotWorldFloorGridNodeName);

    if (!minorVertices->empty())
    {
        geode->addDrawable(createLineGeometry(minorVertices, osg::Vec4(0.55f, 0.58f, 0.62f, 1.0f), 1.0f));
    }
    if (!majorVertices->empty())
    {
        geode->addDrawable(createLineGeometry(majorVertices, osg::Vec4(0.72f, 0.74f, 0.78f, 1.0f), 1.5f));
    }
    if (!axisVertices->empty())
    {
        geode->addDrawable(createLineGeometry(axisVertices, osg::Vec4(0.90f, 0.55f, 0.20f, 1.0f), 2.0f));
    }

    return geode;
}
} // namespace

osg::ref_ptr<osg::Group> createWorldFloorGrid(const RobotWorldFloorGridParams& params)
{
    osg::ref_ptr<osg::Group> root = new osg::Group;
    root->setName(kRobotWorldFloorGridNodeName);
    updateWorldFloorGrid(root.get(), params);
    return root;
}

void updateWorldFloorGrid(osg::Group* floorRoot, const RobotWorldFloorGridParams& params)
{
    if (!floorRoot)
    {
        return;
    }

    floorRoot->removeChildren(0, floorRoot->getNumChildren());
    floorRoot->setNodeMask(params.visible ? 0xffffffffu : 0u);
    if (!params.visible)
    {
        return;
    }

    floorRoot->addChild(buildFloorGridGeode(params));
}
