#include "ui/RobotOsgMeshBuilder.h"
#include "ui/osg/RobotOsgModelInfo.h"
#include "ui/osg/RobotOsgSceneUnits.h"

#include <osg/Array>
#include <osg/Geode>
#include <osg/Geometry>
#include <osg/GL>
#include <osg/LineWidth>
#include <osg/Material>
#include <osg/Point>
#include <osg/PrimitiveSet>
#include <osg/Vec3>
#include <osg/Vec4>

#include <osgUtil/SmoothingVisitor>

#include <algorithm>
#include <cmath>

namespace
{
void ensureGeometryNormals(osg::Geometry& geometry)
{
    osg::Vec3Array* vertices = dynamic_cast<osg::Vec3Array*>(geometry.getVertexArray());
    if (!vertices || vertices->empty())
    {
        return;
    }

    osg::ref_ptr<osg::Vec3Array> normals = new osg::Vec3Array;
    normals->assign(vertices->size(), osg::Vec3(0.0f, 0.0f, 1.0f));

    for (unsigned int setIndex = 0; setIndex < geometry.getNumPrimitiveSets(); ++setIndex)
    {
        osg::PrimitiveSet* primitiveSet = geometry.getPrimitiveSet(setIndex);
        if (!primitiveSet || primitiveSet->getMode() != GL_TRIANGLES)
        {
            continue;
        }

        for (unsigned int index = 0; index + 2 < primitiveSet->getNumIndices(); index += 3)
        {
            const unsigned int i0 = primitiveSet->index(index);
            const unsigned int i1 = primitiveSet->index(index + 1);
            const unsigned int i2 = primitiveSet->index(index + 2);
            if (i0 >= vertices->size() || i1 >= vertices->size() || i2 >= vertices->size())
            {
                continue;
            }

            const osg::Vec3 edge1 = (*vertices)[i1] - (*vertices)[i0];
            const osg::Vec3 edge2 = (*vertices)[i2] - (*vertices)[i0];
            osg::Vec3 normal = edge1 ^ edge2;
            if (normal.length2() <= 1.0e-12f)
            {
                continue;
            }
            normal.normalize();

            (*normals)[i0] = normal;
            (*normals)[i1] = normal;
            (*normals)[i2] = normal;
        }
    }

    geometry.setNormalArray(normals, osg::Array::BIND_PER_VERTEX);
    // CAD 棱边保持硬法线；若缺法线则上面已按三角面填好。
    osgUtil::SmoothingVisitor smoother;
    smoother.setCreaseAngle(osg::PI * 0.49);
    smoother.smooth(geometry);
}
} // namespace

osg::ref_ptr<osg::Node> buildOsgNodeFromOcctMesh(
    const RobotOcctMeshData& mesh,
    const QColor* faceColor,
    bool useImportedNormals)
{
    if (mesh.empty())
    {
        return nullptr;
    }

    osg::ref_ptr<osg::Vec3Array> vertices = new osg::Vec3Array;
    vertices->reserve(mesh.vertices.size() / 3);
    for (size_t index = 0; index + 2 < mesh.vertices.size(); index += 3)
    {
        vertices->push_back(osg::Vec3(
            mesh.vertices[index],
            mesh.vertices[index + 1],
            mesh.vertices[index + 2]));
    }

    osg::ref_ptr<osg::DrawElementsUInt> indices = new osg::DrawElementsUInt(GL_TRIANGLES);
    indices->reserve(mesh.indices.size());
    for (const uint32_t index : mesh.indices)
    {
        indices->push_back(index);
    }

    osg::ref_ptr<osg::Geometry> geometry = new osg::Geometry;
    geometry->setVertexArray(vertices);
    geometry->addPrimitiveSet(indices);

    const bool hasImportedNormals =
        useImportedNormals &&
        mesh.normals.size() == mesh.vertices.size();
    if (hasImportedNormals)
    {
        osg::ref_ptr<osg::Vec3Array> normals = new osg::Vec3Array;
        normals->reserve(mesh.normals.size() / 3);
        for (size_t index = 0; index + 2 < mesh.normals.size(); index += 3)
        {
            normals->push_back(osg::Vec3(
                mesh.normals[index],
                mesh.normals[index + 1],
                mesh.normals[index + 2]));
        }
        geometry->setNormalArray(normals, osg::Array::BIND_PER_VERTEX);
    }
    else
    {
        ensureGeometryNormals(*geometry);
    }

    geometry->setUseDisplayList(false);
    geometry->setUseVertexBufferObjects(true);

    osg::StateSet* stateSet = geometry->getOrCreateStateSet();
    stateSet->setMode(GL_LIGHTING, osg::StateAttribute::ON);
    // 双面光照，避免法线朝向不一致时一面发黑、看起来像“没上色”。
    stateSet->setMode(GL_LIGHT_MODEL_TWO_SIDE, osg::StateAttribute::ON);
    stateSet->setMode(GL_NORMALIZE, osg::StateAttribute::ON);
    stateSet->setMode(GL_CULL_FACE, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);

    const QColor resolvedColor = (faceColor && faceColor->isValid())
        ? *faceColor
        : robotOsgDefaultModelColor();
    const osg::Vec4 osgFaceColor(
        static_cast<float>(resolvedColor.redF()),
        static_cast<float>(resolvedColor.greenF()),
        static_cast<float>(resolvedColor.blueF()),
        static_cast<float>(resolvedColor.alphaF()));

    osg::ref_ptr<osg::Vec4Array> colors = new osg::Vec4Array;
    colors->push_back(osgFaceColor);
    geometry->setColorArray(colors, osg::Array::BIND_OVERALL);

    // ColorMode::OFF：光照时只用 Material，不被顶点色/默认白覆盖；
    // 关闭光照时仍靠顶点色着色。
    osg::ref_ptr<osg::Material> material = new osg::Material;
    material->setColorMode(osg::Material::OFF);
    material->setAmbient(osg::Material::FRONT_AND_BACK, osgFaceColor * 0.45f);
    material->setDiffuse(osg::Material::FRONT_AND_BACK, osgFaceColor);
    material->setSpecular(osg::Material::FRONT_AND_BACK, osg::Vec4(0.25f, 0.25f, 0.25f, 1.0f));
    material->setEmission(osg::Material::FRONT_AND_BACK, osgFaceColor * 0.06f);
    material->setShininess(osg::Material::FRONT_AND_BACK, 32.0f);
    stateSet->setAttributeAndModes(material, osg::StateAttribute::ON);

    osg::ref_ptr<osg::Geode> geode = new osg::Geode;
    geode->addDrawable(geometry);
    return geode;
}

osg::ref_ptr<osg::Node> buildOsgNodeFromColoredPointCloud(const RobotColoredPointCloud& cloud)
{
    const int pointCount = cloud.pointCount();
    if (pointCount <= 0)
    {
        return nullptr;
    }

    osg::ref_ptr<osg::Vec3Array> vertices = new osg::Vec3Array;
    vertices->reserve(pointCount);
    osg::ref_ptr<osg::Vec4Array> colors = new osg::Vec4Array;
    colors->reserve(pointCount);

    for (const auto& point : cloud.cloud)
    {
        vertices->push_back(osg::Vec3(
            RobotOsgSceneUnits::metersToSceneF(point.x),
            RobotOsgSceneUnits::metersToSceneF(point.y),
            RobotOsgSceneUnits::metersToSceneF(point.z)));
        colors->push_back(osg::Vec4(
            point.r / 255.0f,
            point.g / 255.0f,
            point.b / 255.0f,
            1.0f));
    }

    osg::ref_ptr<osg::Geometry> geometry = new osg::Geometry;
    geometry->setVertexArray(vertices);
    geometry->setColorArray(colors, osg::Array::BIND_PER_VERTEX);
    geometry->addPrimitiveSet(new osg::DrawArrays(GL_POINTS, 0, pointCount));
    geometry->setUseDisplayList(false);
    geometry->setUseVertexBufferObjects(true);

    osg::StateSet* stateSet = geometry->getOrCreateStateSet();
    stateSet->setMode(
        GL_LIGHTING,
        osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
    stateSet->setAttribute(new osg::Point(2.0f), osg::StateAttribute::ON);

    osg::ref_ptr<osg::Geode> geode = new osg::Geode;
    geode->setName("RobotPointCloudGeode");
    geode->addDrawable(geometry);

    // 法向短线（抽样，避免过密）
    if (cloud.hasNormals())
    {
        constexpr int kMaxNormalLines = 2500;
        const int stride = std::max(1, pointCount / kMaxNormalLines);
        const float lengthM = 0.008f;

        osg::ref_ptr<osg::Vec3Array> normalVerts = new osg::Vec3Array;
        normalVerts->reserve(static_cast<unsigned int>((pointCount / stride + 1) * 2));
        for (int index = 0; index < pointCount; index += stride)
        {
            const auto& point = cloud.cloud.points[static_cast<std::size_t>(index)];
            const auto& normal = cloud.normals.points[static_cast<std::size_t>(index)];
            if (!std::isfinite(normal.normal_x) || !std::isfinite(normal.normal_y) ||
                !std::isfinite(normal.normal_z))
            {
                continue;
            }
            const float nx = normal.normal_x;
            const float ny = normal.normal_y;
            const float nz = normal.normal_z;
            normalVerts->push_back(osg::Vec3(
                RobotOsgSceneUnits::metersToSceneF(point.x),
                RobotOsgSceneUnits::metersToSceneF(point.y),
                RobotOsgSceneUnits::metersToSceneF(point.z)));
            normalVerts->push_back(osg::Vec3(
                RobotOsgSceneUnits::metersToSceneF(point.x + nx * lengthM),
                RobotOsgSceneUnits::metersToSceneF(point.y + ny * lengthM),
                RobotOsgSceneUnits::metersToSceneF(point.z + nz * lengthM)));
        }

        if (!normalVerts->empty())
        {
            osg::ref_ptr<osg::Geometry> normalGeom = new osg::Geometry;
            normalGeom->setVertexArray(normalVerts.get());
            osg::ref_ptr<osg::Vec4Array> normalColors = new osg::Vec4Array;
            normalColors->push_back(osg::Vec4(0.15f, 0.75f, 1.0f, 1.0f));
            normalGeom->setColorArray(normalColors.get(), osg::Array::BIND_OVERALL);
            normalGeom->addPrimitiveSet(new osg::DrawArrays(
                GL_LINES,
                0,
                static_cast<GLsizei>(normalVerts->size())));
            osg::StateSet* normalState = normalGeom->getOrCreateStateSet();
            normalState->setMode(GL_LIGHTING, osg::StateAttribute::OFF);
            normalState->setAttributeAndModes(new osg::LineWidth(1.5f), osg::StateAttribute::ON);
            geode->addDrawable(normalGeom.get());
        }
    }

    return geode;
}

osg::ref_ptr<osg::Node> buildOsgNodeFromCameraSightLines(
    const RobotColoredPointCloud& cloud,
    int maxLines)
{
    const int pointCount = cloud.pointCount();
    if (pointCount <= 0 || maxLines <= 0)
    {
        return nullptr;
    }

    const int stride = std::max(1, (pointCount + maxLines - 1) / maxLines);
    osg::ref_ptr<osg::Vec3Array> vertices = new osg::Vec3Array;
    vertices->reserve(static_cast<unsigned int>((pointCount / stride + 1) * 2));

    const osg::Vec3 origin(0.0f, 0.0f, 0.0f);
    for (int index = 0; index < pointCount; index += stride)
    {
        const auto& point = cloud.cloud.points[static_cast<std::size_t>(index)];
        if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z))
        {
            continue;
        }
        vertices->push_back(origin);
        vertices->push_back(osg::Vec3(
            RobotOsgSceneUnits::metersToSceneF(point.x),
            RobotOsgSceneUnits::metersToSceneF(point.y),
            RobotOsgSceneUnits::metersToSceneF(point.z)));
    }

    if (vertices->empty())
    {
        return nullptr;
    }

    osg::ref_ptr<osg::Geometry> geometry = new osg::Geometry;
    geometry->setVertexArray(vertices.get());
    osg::ref_ptr<osg::Vec4Array> colors = new osg::Vec4Array;
    colors->push_back(osg::Vec4(1.0f, 0.92f, 0.2f, 1.0f));
    geometry->setColorArray(colors.get(), osg::Array::BIND_OVERALL);
    geometry->addPrimitiveSet(new osg::DrawArrays(
        GL_LINES,
        0,
        static_cast<GLsizei>(vertices->size())));
    geometry->setUseDisplayList(false);
    geometry->setUseVertexBufferObjects(true);

    osg::StateSet* stateSet = geometry->getOrCreateStateSet();
    stateSet->setMode(GL_LIGHTING, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
    stateSet->setAttributeAndModes(new osg::LineWidth(1.25f), osg::StateAttribute::ON);

    osg::ref_ptr<osg::Geode> geode = new osg::Geode;
    geode->setName("RobotFeatureSightLinesGeode");
    geode->addDrawable(geometry.get());
    return geode;
}
