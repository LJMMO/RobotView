#include "ui/osg/RobotOsgExcavationPreview.h"

#include <cmath>

#include <osg/Array>
#include <osg/Geode>
#include <osg/Geometry>
#include <osg/Group>
#include <osg/LineWidth>
#include <osg/Material>
#include <osg/MatrixTransform>
#include <osg/PrimitiveSet>
#include <osg/StateSet>

namespace
{
    constexpr int kCircleSegments = 48;

    osg::Matrixd matrixFromNormalAndPoint(const osg::Vec3d& point, const osg::Vec3d& axisZ)
    {
        osg::Vec3d zAxis = axisZ;
        const double zLength = zAxis.length();
        if (zLength > 1.0e-12)
        {
            zAxis /= zLength;
        }
        else
        {
            zAxis.set(0.0, 0.0, 1.0);
        }

        osg::Vec3d helper = std::abs(zAxis.z()) < 0.9 ? osg::Vec3d(0.0, 0.0, 1.0) : osg::Vec3d(0.0, 1.0, 0.0);
        osg::Vec3d xAxis = helper ^ zAxis;
        const double xLength = xAxis.length();
        if (xLength > 1.0e-12)
        {
            xAxis /= xLength;
        }
        else
        {
            xAxis.set(1.0, 0.0, 0.0);
        }

        const osg::Vec3d yAxis = zAxis ^ xAxis;

        osg::Matrixd matrix;
        matrix.set(
            xAxis.x(), yAxis.x(), zAxis.x(), 0.0,
            xAxis.y(), yAxis.y(), zAxis.y(), 0.0,
            xAxis.z(), yAxis.z(), zAxis.z(), 0.0,
            point.x(), point.y(), point.z(), 1.0);
        return matrix;
    }

    osg::ref_ptr<osg::Geometry> buildLoopGeometry(
        const osg::Vec3Array& vertices,
        const osg::Vec4& color)
    {
        osg::ref_ptr<osg::Geometry> geometry = new osg::Geometry;
        geometry->setVertexArray(new osg::Vec3Array(vertices));
        geometry->addPrimitiveSet(new osg::DrawArrays(osg::PrimitiveSet::LINE_LOOP, 0, static_cast<int>(vertices.size())));
        geometry->setUseDisplayList(false);
        geometry->setUseVertexBufferObjects(false);

        osg::StateSet* stateSet = geometry->getOrCreateStateSet();
        stateSet->setMode(GL_LIGHTING, osg::StateAttribute::OFF);
        stateSet->setAttribute(new osg::LineWidth(2.0f), osg::StateAttribute::ON);

        osg::ref_ptr<osg::Material> material = new osg::Material;
        material->setDiffuse(osg::Material::FRONT_AND_BACK, color);
        material->setEmission(osg::Material::FRONT_AND_BACK, osg::Vec4(color.x() * 0.45f, color.y() * 0.45f, color.z() * 0.45f, 1.0f));
        stateSet->setAttribute(material, osg::StateAttribute::ON);

        return geometry;
    }

    osg::ref_ptr<osg::Geometry> buildCircleGeometry(double radius, const osg::Vec4& color)
    {
        osg::ref_ptr<osg::Vec3Array> vertices = new osg::Vec3Array;
        vertices->reserve(static_cast<unsigned int>(kCircleSegments));
        for (int index = 0; index < kCircleSegments; ++index)
        {
            const double angle = (static_cast<double>(index) / static_cast<double>(kCircleSegments)) * 2.0 * 3.14159265358979323846;
            vertices->push_back(osg::Vec3(
                static_cast<float>(std::cos(angle) * radius),
                static_cast<float>(std::sin(angle) * radius),
                0.0f));
        }

        return buildLoopGeometry(*vertices, color);
    }

    osg::ref_ptr<osg::Geometry> buildRectangleGeometry(double halfWidth, const osg::Vec4& color)
    {
        osg::ref_ptr<osg::Vec3Array> vertices = new osg::Vec3Array;
        const float half = static_cast<float>(halfWidth);
        vertices->push_back(osg::Vec3(-half, -half, 0.0f));
        vertices->push_back(osg::Vec3(half, -half, 0.0f));
        vertices->push_back(osg::Vec3(half, half, 0.0f));
        vertices->push_back(osg::Vec3(-half, half, 0.0f));
        return buildLoopGeometry(*vertices, color);
    }

    osg::Vec4 previewColorForTool(RobotOsgModelEditTool tool)
    {
        switch (tool)
        {
        case RobotOsgModelEditTool::VisualHole:
            return osg::Vec4(0.55f, 0.35f, 0.95f, 1.0f);
        case RobotOsgModelEditTool::CircularFill:
            return osg::Vec4(0.25f, 0.85f, 0.45f, 1.0f);
        case RobotOsgModelEditTool::BoxCut:
            return osg::Vec4(0.95f, 0.45f, 0.20f, 1.0f);
        case RobotOsgModelEditTool::CircularExcavation:
        default:
            return osg::Vec4(1.0f, 0.78f, 0.12f, 1.0f);
        }
    }
}

void RobotOsgExcavationPreview::attachTo(osg::Group* parent)
{
    if (!root_)
    {
        root_ = new osg::Group;
        root_->setName("RobotExcavationPreviewRoot");
        transform_ = new osg::MatrixTransform;
        geode_ = new osg::Geode;
        geode_->setNodeMask(0x0);
        transform_->addChild(geode_);
        root_->addChild(transform_);
    }

    if (parent && root_->getNumParents() == 0)
    {
        parent->addChild(root_);
    }
}

void RobotOsgExcavationPreview::clear()
{
    if (geode_)
    {
        geode_->removeDrawables(0, geode_->getNumDrawables());
        geode_->setNodeMask(0x0);
    }
}

void RobotOsgExcavationPreview::updateToolPreview(
    RobotOsgModelEditTool tool,
    const osg::Vec3d& worldPoint,
    const osg::Vec3d& worldNormalIntoBody,
    double primarySize)
{
    if (!transform_ || !geode_ || primarySize <= 1.0e-9)
    {
        clear();
        return;
    }

    const osg::Vec4 color = previewColorForTool(tool);
    geode_->removeDrawables(0, geode_->getNumDrawables());

    if (tool == RobotOsgModelEditTool::BoxCut)
    {
        geode_->addDrawable(buildRectangleGeometry(primarySize * 0.5, color));
    }
    else
    {
        geode_->addDrawable(buildCircleGeometry(primarySize, color));
    }

    geode_->setNodeMask(~0u);
    transform_->setMatrix(matrixFromNormalAndPoint(worldPoint, worldNormalIntoBody));
}
