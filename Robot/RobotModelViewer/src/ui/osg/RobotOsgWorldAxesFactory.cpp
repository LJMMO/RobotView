#include "ui/osg/RobotOsgWorldAxesFactory.h"

#include <algorithm>
#include <cmath>

#include <osg/Geode>
#include <osg/GL>
#include <osg/Material>
#include <osg/MatrixTransform>
#include <osg/Shape>
#include <osg/ShapeDrawable>

namespace
{
    osg::ref_ptr<osg::ShapeDrawable> createColoredDrawable(
        osg::Shape* shape,
        const osg::Vec4& color,
        osg::TessellationHints* hints)
    {
        osg::ref_ptr<osg::ShapeDrawable> drawable = new osg::ShapeDrawable(shape);
        drawable->setColor(color);
        drawable->setTessellationHints(hints);
        return drawable;
    }

    void applySolidAxisState(osg::StateSet* stateSet, const osg::Vec4& color)
    {
        stateSet->setMode(GL_LIGHTING, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
        stateSet->setMode(GL_BLEND, osg::StateAttribute::OFF);

        osg::ref_ptr<osg::Material> material = new osg::Material;
        material->setColorMode(osg::Material::OFF);
        material->setAmbient(osg::Material::FRONT_AND_BACK, color);
        material->setDiffuse(osg::Material::FRONT_AND_BACK, color);
        material->setEmission(osg::Material::FRONT_AND_BACK, osg::Vec4(
            color.x() * 0.18f,
            color.y() * 0.18f,
            color.z() * 0.18f,
            1.0f));
        stateSet->setAttribute(material, osg::StateAttribute::ON | osg::StateAttribute::OVERRIDE);
    }

    osg::ref_ptr<osg::MatrixTransform> createAxisArrow(
        const osg::Vec3& direction,
        const osg::Vec4& color,
        float axisLength,
        osg::TessellationHints* hints)
    {
        const float shaftLength = axisLength * 0.74f;
        const float headLength = axisLength * 0.26f;
        const float shaftRadius = axisLength * 0.018f;
        const float headRadius = shaftRadius * 2.0f;

        osg::ref_ptr<osg::Geode> geode = new osg::Geode;

        osg::ref_ptr<osg::Cylinder> shaft = new osg::Cylinder(
            osg::Vec3(0.0f, 0.0f, shaftLength * 0.5f),
            shaftRadius,
            shaftLength);
        geode->addDrawable(createColoredDrawable(shaft.get(), color, hints));

        // OSG Cone 几何体会沿 Z 轴下移 height * 0.25，需补偿使底面与圆柱顶端对齐。
        const float headCenterZ = shaftLength + headLength * 0.75f;
        osg::ref_ptr<osg::Cone> head = new osg::Cone(
            osg::Vec3(0.0f, 0.0f, headCenterZ),
            headRadius,
            headLength);
        geode->addDrawable(createColoredDrawable(head.get(), color, hints));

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
        transform->setMatrix(rotation);
        transform->addChild(geode);
        applySolidAxisState(transform->getOrCreateStateSet(), color);
        return transform;
    }
}

osg::ref_ptr<osg::Group> createWorldAxes(float axisLength, bool showX, bool showY, bool showZ)
{
    osg::ref_ptr<osg::TessellationHints> hints = new osg::TessellationHints;
    hints->setDetailRatio(0.55f);

    osg::ref_ptr<osg::Group> axesGroup = new osg::Group;
    axesGroup->setName("RobotWorldAxes");

    osg::ref_ptr<osg::Geode> originGeode = new osg::Geode;
    const float originRadius = axisLength * 0.028f;
    osg::ref_ptr<osg::Sphere> originSphere = new osg::Sphere(osg::Vec3(0.0f, 0.0f, 0.0f), originRadius);
    originGeode->addDrawable(createColoredDrawable(
        originSphere.get(),
        osg::Vec4(0.82f, 0.84f, 0.88f, 1.0f),
        hints.get()));
    applySolidAxisState(
        originGeode->getOrCreateStateSet(),
        osg::Vec4(0.82f, 0.84f, 0.88f, 1.0f));
    axesGroup->addChild(originGeode);

    // 与 osgManipulator / CAD 惯例一致：X 红、Y 绿、Z 蓝。
    if (showX)
    {
        axesGroup->addChild(createAxisArrow(
            osg::Vec3(1.0f, 0.0f, 0.0f),
            osg::Vec4(0.92f, 0.18f, 0.18f, 1.0f),
            axisLength,
            hints.get()));
    }
    if (showY)
    {
        axesGroup->addChild(createAxisArrow(
            osg::Vec3(0.0f, 1.0f, 0.0f),
            osg::Vec4(0.22f, 0.86f, 0.28f, 1.0f),
            axisLength,
            hints.get()));
    }
    if (showZ)
    {
        axesGroup->addChild(createAxisArrow(
            osg::Vec3(0.0f, 0.0f, 1.0f),
            osg::Vec4(0.22f, 0.48f, 0.95f, 1.0f),
            axisLength,
            hints.get()));
    }

    return axesGroup;
}

const char kRobotWaypointAxesScaleNodeName[] = "RobotWaypointAxesScale";

namespace
{
    constexpr double kWaypointAxisReferenceDistanceMm = 2000.0;
}

osg::ref_ptr<osg::MatrixTransform> createScalableWorldAxes(float referenceAxisLengthMm)
{
    osg::ref_ptr<osg::MatrixTransform> scaleTransform = new osg::MatrixTransform;
    scaleTransform->setName(kRobotWaypointAxesScaleNodeName);
    scaleTransform->addChild(createWorldAxes(referenceAxisLengthMm).get());
    return scaleTransform;
}

float computeWaypointAxisLengthFromCameraDistance(double cameraDistanceMm)
{
    if (!std::isfinite(cameraDistanceMm) || cameraDistanceMm <= 0.0)
    {
        return kRobotWaypointAxisReferenceLengthMm;
    }

    const float scaled = static_cast<float>(
        cameraDistanceMm * (kRobotWaypointAxisReferenceLengthMm / kWaypointAxisReferenceDistanceMm));
    return std::clamp(scaled, kRobotWaypointAxisLengthMinMm, kRobotWaypointAxisLengthMaxMm);
}

void setWorldAxesUniformScale(
    osg::MatrixTransform* scaleNode,
    float axisLengthMm,
    float referenceAxisLengthMm)
{
    if (!scaleNode || referenceAxisLengthMm <= 0.0f)
    {
        return;
    }

    const float uniformScale = axisLengthMm / referenceAxisLengthMm;
    scaleNode->setMatrix(osg::Matrix::scale(uniformScale, uniformScale, uniformScale));
}
