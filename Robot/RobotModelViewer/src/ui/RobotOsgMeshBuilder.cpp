#include "ui/RobotOsgMeshBuilder.h"
#include "ui/osg/RobotOsgModelInfo.h"
#include <osg/Array>
#include <osg/BlendFunc>
#include <osg/Geode>
#include <osg/Geometry>
#include <osg/GL>
#include <osg/Group>
#include <osg/LineWidth>
#include <osg/Material>
#include <osg/Point>
#include <osg/PolygonOffset>
#include <osg/PrimitiveSet>
#include <osg/Vec3>
#include <osg/Vec4>

#include <osgUtil/SmoothingVisitor>

#include <algorithm>
#include <cmath>
#include <vector>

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

    float minX = 0.0f;
    float minY = 0.0f;
    float minZ = 0.0f;
    float maxX = 0.0f;
    float maxY = 0.0f;
    float maxZ = 0.0f;
    bool hasPoint = false;
    for (const auto& point : cloud.cloud)
    {
        const float x = point.x;
        const float y = point.y;
        const float z = point.z;
        if (!hasPoint)
        {
            minX = maxX = x;
            minY = maxY = y;
            minZ = maxZ = z;
            hasPoint = true;
            continue;
        }
        minX = std::min(minX, x);
        minY = std::min(minY, y);
        minZ = std::min(minZ, z);
        maxX = std::max(maxX, x);
        maxY = std::max(maxY, y);
        maxZ = std::max(maxZ, z);
    }
    if (!hasPoint)
    {
        return nullptr;
    }

    const float extent = std::max({maxX - minX, maxY - minY, maxZ - minZ, 0.0f});
    constexpr int kPointsPerChunk = 100000;
    int divisions = 1;
    if (pointCount > kPointsPerChunk && extent > 1.0e-3f)
    {
        divisions = static_cast<int>(std::ceil(std::cbrt(
            static_cast<double>(pointCount) / static_cast<double>(kPointsPerChunk))));
        divisions = std::clamp(divisions, 1, 16);
    }
    const float cell = (divisions <= 1 || extent <= 1.0e-3f)
        ? std::max(extent, 1.0f)
        : extent / static_cast<float>(divisions);

    auto cellIndex = [&](float value, float minValue) {
        if (divisions <= 1)
        {
            return 0;
        }
        int index = static_cast<int>(std::floor((value - minValue) / cell));
        if (index < 0)
        {
            index = 0;
        }
        if (index >= divisions)
        {
            index = divisions - 1;
        }
        return index;
    };

    struct Chunk
    {
        osg::ref_ptr<osg::Vec3Array> vertices = new osg::Vec3Array;
        osg::ref_ptr<osg::Vec4Array> colors = new osg::Vec4Array;
    };
    const int cellCount = divisions * divisions * divisions;
    std::vector<Chunk> chunks(static_cast<std::size_t>(std::max(cellCount, 1)));
    for (const auto& point : cloud.cloud)
    {
        const float x = point.x;
        const float y = point.y;
        const float z = point.z;
        const int slot = cellIndex(x, minX) + divisions * (cellIndex(y, minY) + divisions * cellIndex(z, minZ));
        Chunk& chunk = chunks[static_cast<std::size_t>(slot)];
        if (!chunk.vertices)
        {
            chunk.vertices = new osg::Vec3Array;
            chunk.colors = new osg::Vec4Array;
        }
        chunk.vertices->push_back(osg::Vec3(x, y, z));
        chunk.colors->push_back(osg::Vec4(
            point.r / 255.0f,
            point.g / 255.0f,
            point.b / 255.0f,
            1.0f));
    }

    osg::ref_ptr<osg::Group> root = new osg::Group;
    root->setName("RobotPointCloud");
    for (Chunk& chunk : chunks)
    {
        if (!chunk.vertices || chunk.vertices->empty())
        {
            continue;
        }
        osg::ref_ptr<osg::Geometry> geometry = new osg::Geometry;
        geometry->setVertexArray(chunk.vertices.get());
        geometry->setColorArray(chunk.colors.get(), osg::Array::BIND_PER_VERTEX);
        geometry->addPrimitiveSet(new osg::DrawArrays(
            GL_POINTS,
            0,
            static_cast<int>(chunk.vertices->size())));
        geometry->setUseDisplayList(false);
        geometry->setUseVertexBufferObjects(true);
        geometry->setDataVariance(osg::Object::STATIC);
        osg::StateSet* stateSet = geometry->getOrCreateStateSet();
        stateSet->setMode(
            GL_LIGHTING,
            osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
        stateSet->setAttribute(new osg::Point(2.0f), osg::StateAttribute::ON);

        osg::ref_ptr<osg::Geode> geode = new osg::Geode;
        geode->setName("RobotPointCloudGeode");
        geode->addDrawable(geometry.get());
        root->addChild(geode.get());
    }

    // 法向短线是辅助显示，点云本体不受这条上限影响。
    if (cloud.hasNormals())
    {
        constexpr int kMaxNormalLines = 2500;
        const int stride = std::max(1, pointCount / kMaxNormalLines);
        const float lengthMm = 8.0f;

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
            normalVerts->push_back(osg::Vec3(point.x, point.y, point.z));
            normalVerts->push_back(osg::Vec3(
                point.x + nx * lengthMm,
                point.y + ny * lengthMm,
                point.z + nz * lengthMm));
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
            osg::ref_ptr<osg::Geode> normalGeode = new osg::Geode;
            normalGeode->setName("RobotPointCloudNormals");
            normalGeode->addDrawable(normalGeom.get());
            root->addChild(normalGeode.get());
        }
    }

    return root;
}

osg::ref_ptr<osg::Node> buildOsgNodeFromTriangleMeshMm(
    const std::vector<std::array<float, 3>>& verticesMm,
    const std::vector<unsigned int>& triangleIndices)
{
    if (verticesMm.empty() || triangleIndices.size() < 3 || triangleIndices.size() % 3 != 0)
    {
        return nullptr;
    }

    osg::ref_ptr<osg::Vec3Array> vertices = new osg::Vec3Array;
    vertices->reserve(verticesMm.size());
    for (const std::array<float, 3>& point : verticesMm)
    {
        vertices->push_back(osg::Vec3(point[0], point[1], point[2]));
    }

    osg::ref_ptr<osg::DrawElementsUInt> triangles =
        new osg::DrawElementsUInt(GL_TRIANGLES, triangleIndices.size());
    for (std::size_t index = 0; index < triangleIndices.size(); ++index)
    {
        if (triangleIndices[index] >= verticesMm.size())
        {
            return nullptr;
        }
        (*triangles)[index] = triangleIndices[index];
    }

    osg::ref_ptr<osg::Geometry> geometry = new osg::Geometry;
    geometry->setVertexArray(vertices.get());
    osg::ref_ptr<osg::Vec4Array> colors = new osg::Vec4Array;
    colors->push_back(osg::Vec4(0.55f, 0.75f, 1.0f, 0.45f));
    geometry->setColorArray(colors.get(), osg::Array::BIND_OVERALL);
    geometry->addPrimitiveSet(triangles.get());
    geometry->setUseDisplayList(false);
    geometry->setUseVertexBufferObjects(true);

    osg::StateSet* stateSet = geometry->getOrCreateStateSet();
    stateSet->setMode(GL_LIGHTING, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
    stateSet->setMode(GL_BLEND, osg::StateAttribute::ON | osg::StateAttribute::OVERRIDE);
    stateSet->setMode(GL_CULL_FACE, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
    stateSet->setAttributeAndModes(
        new osg::BlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA),
        osg::StateAttribute::ON);
    stateSet->setAttributeAndModes(new osg::PolygonOffset(1.0f, 1.0f), osg::StateAttribute::ON);
    stateSet->setRenderingHint(osg::StateSet::TRANSPARENT_BIN);

    osg::ref_ptr<osg::Geode> geode = new osg::Geode;
    geode->setName("RobotFeatureSurfaceMeshGeode");
    geode->addDrawable(geometry.get());
    return geode;
}
