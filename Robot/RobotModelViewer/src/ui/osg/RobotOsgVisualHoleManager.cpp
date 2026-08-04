#include "ui/osg/RobotOsgVisualHoleManager.h"

#include "ui/osg/RobotOsgSceneModelData.h"

#include <algorithm>
#include <cmath>

#include <osg/Array>
#include <osg/Geode>
#include <osg/Geometry>
#include <osg/Group>
#include <osg/Image>
#include <osg/Material>
#include <osg/MatrixTransform>
#include <osg/PolygonOffset>
#include <osg/PrimitiveSet>
#include <osg/Program>
#include <osg/Shader>
#include <osg/StateSet>
#include <osg/Texture2D>
#include <osg/Uniform>

namespace
{
    constexpr const char* kVisualHoleOverlayName = "RobotVisualHoleOverlay";
    constexpr int kDecalSegments = 48;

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

    const char* kHoleVertexShader = R"(
#version 120
varying vec3 vObjectPos;
void main()
{
    vObjectPos = gl_Vertex.xyz;
    gl_Position = ftransform();
}
)";

    const char* kHoleFragmentShader = R"(
#version 120
varying vec3 vObjectPos;
uniform int uHoleCount;
uniform sampler2D uHoleData;

float holeMask(vec3 position)
{
    for (int index = 0; index < uHoleCount; ++index)
    {
        float row = (float(index) + 0.5) / float(uHoleCount);
        vec4 pack0 = texture2D(uHoleData, vec2(0.25, row));
        vec4 pack1 = texture2D(uHoleData, vec2(0.75, row));

        vec3 center = pack0.xyz;
        float radius = pack0.w;
        vec3 axis = pack1.xyz;
        float depth = pack1.w;
        float axisLength = length(axis);
        if (axisLength <= 1.0e-6)
        {
            continue;
        }
        axis /= axisLength;

        vec3 offset = position - center;
        float along = dot(offset, axis);
        if (along < 0.0 || along > depth)
        {
            continue;
        }

        vec3 radial = offset - axis * along;
        if (length(radial) <= radius)
        {
            return 1.0;
        }
    }
    return 0.0;
}

void main()
{
    vec4 color = gl_FrontMaterial.diffuse;
    float mask = holeMask(vObjectPos);
    color.rgb *= mix(1.0, 0.08, mask);
    color.a = mix(color.a, 0.35, mask * 0.65);
    gl_FragColor = color;
}
)";

    osg::ref_ptr<osg::Image> buildHoleDataImage(const std::vector<RobotOsgVisualHoleRecord>& holes)
    {
        const int holeCount = static_cast<int>(holes.size());
        if (holeCount <= 0)
        {
            return nullptr;
        }

        osg::ref_ptr<osg::Image> image = new osg::Image;
        image->allocateImage(2, holeCount, 1, GL_RGBA, GL_FLOAT);
        image->setInternalTextureFormat(GL_RGBA32F_ARB);
        float* pixels = reinterpret_cast<float*>(image->data());
        if (!pixels)
        {
            return nullptr;
        }

        for (int row = 0; row < holeCount; ++row)
        {
            const RobotOsgVisualHoleRecord& hole = holes[static_cast<size_t>(row)];
            osg::Vec3d axis = hole.localAxis;
            const double axisLength = axis.length();
            if (axisLength > 1.0e-12)
            {
                axis /= axisLength;
            }

            float* pack0 = pixels + static_cast<size_t>((row * 2 + 0) * 4);
            pack0[0] = static_cast<float>(hole.localPoint.x());
            pack0[1] = static_cast<float>(hole.localPoint.y());
            pack0[2] = static_cast<float>(hole.localPoint.z());
            pack0[3] = static_cast<float>(hole.radius);

            float* pack1 = pixels + static_cast<size_t>((row * 2 + 1) * 4);
            pack1[0] = static_cast<float>(axis.x());
            pack1[1] = static_cast<float>(axis.y());
            pack1[2] = static_cast<float>(axis.z());
            pack1[3] = static_cast<float>(hole.depth);
        }

        return image;
    }

    void clearMeshHoleShaderState(osg::StateSet* stateSet)
    {
        if (!stateSet)
        {
            return;
        }

        stateSet->removeAttribute(osg::StateAttribute::PROGRAM);
        stateSet->removeUniform("uHoleCount");
        stateSet->removeUniform("uHoleData");
        stateSet->removeTextureAttribute(RobotOsgVisualHoleManager::kHoleDataTextureUnit, osg::StateAttribute::TEXTURE);
    }
}

std::vector<RobotOsgVisualHoleRecord>& RobotOsgVisualHoleManager::holesForModel(const QString& modelId)
{
    for (auto& entry : modelHoles_)
    {
        if (entry.first == modelId)
        {
            return entry.second;
        }
    }

    modelHoles_.push_back({modelId, {}});
    return modelHoles_.back().second;
}

int RobotOsgVisualHoleManager::holeCount(const QString& modelId) const
{
    for (const auto& entry : modelHoles_)
    {
        if (entry.first == modelId)
        {
            return static_cast<int>(entry.second.size());
        }
    }
    return 0;
}

osg::MatrixTransform* RobotOsgVisualHoleManager::contentOffsetOf(osg::MatrixTransform* wrapper) const
{
    if (!wrapper || wrapper->getNumChildren() == 0)
    {
        return nullptr;
    }
    return dynamic_cast<osg::MatrixTransform*>(wrapper->getChild(0));
}

osg::Node* RobotOsgVisualHoleManager::meshNodeOf(osg::MatrixTransform* contentOffset) const
{
    if (!contentOffset)
    {
        return nullptr;
    }

    for (unsigned int index = 0; index < contentOffset->getNumChildren(); ++index)
    {
        osg::Node* child = contentOffset->getChild(index);
        if (!child || child->getName() == kVisualHoleOverlayName)
        {
            continue;
        }
        return child;
    }
    return nullptr;
}

osg::Group* RobotOsgVisualHoleManager::ensureOverlayRoot(osg::MatrixTransform* contentOffset)
{
    if (!contentOffset)
    {
        return nullptr;
    }

    for (unsigned int index = 0; index < contentOffset->getNumChildren(); ++index)
    {
        if (osg::Group* group = dynamic_cast<osg::Group*>(contentOffset->getChild(index)))
        {
            if (group->getName() == kVisualHoleOverlayName)
            {
                return group;
            }
        }
    }

    osg::ref_ptr<osg::Group> overlayRoot = new osg::Group;
    overlayRoot->setName(kVisualHoleOverlayName);
    contentOffset->addChild(overlayRoot);
    return overlayRoot;
}

osg::Node* RobotOsgVisualHoleManager::buildDecalNode(const RobotOsgVisualHoleRecord& record) const
{
    osg::ref_ptr<osg::Vec3Array> vertices = new osg::Vec3Array;
    vertices->reserve(static_cast<unsigned int>(kDecalSegments));
    for (int index = 0; index < kDecalSegments; ++index)
    {
        const double angle = (static_cast<double>(index) / static_cast<double>(kDecalSegments)) * 2.0 * 3.14159265358979323846;
        vertices->push_back(osg::Vec3(
            static_cast<float>(std::cos(angle) * record.radius),
            static_cast<float>(std::sin(angle) * record.radius),
            0.0f));
    }

    osg::ref_ptr<osg::Geometry> rimGeometry = new osg::Geometry;
    rimGeometry->setVertexArray(vertices);
    rimGeometry->addPrimitiveSet(new osg::DrawArrays(osg::PrimitiveSet::LINE_LOOP, 0, kDecalSegments));
    rimGeometry->setUseDisplayList(false);
    rimGeometry->setUseVertexBufferObjects(false);

    osg::StateSet* rimState = rimGeometry->getOrCreateStateSet();
    rimState->setMode(GL_LIGHTING, osg::StateAttribute::OFF);
    osg::ref_ptr<osg::Material> rimMaterial = new osg::Material;
    rimMaterial->setDiffuse(osg::Material::FRONT_AND_BACK, osg::Vec4(0.05f, 0.05f, 0.05f, 0.95f));
    rimMaterial->setEmission(osg::Material::FRONT_AND_BACK, osg::Vec4(0.02f, 0.02f, 0.02f, 1.0f));
    rimState->setAttribute(rimMaterial, osg::StateAttribute::ON);
    rimState->setAttribute(new osg::PolygonOffset(-2.0f, -2.0f), osg::StateAttribute::ON);
    rimState->setMode(GL_POLYGON_OFFSET_LINE, osg::StateAttribute::ON);

    osg::ref_ptr<osg::Vec3Array> fillVertices = new osg::Vec3Array(*vertices);
    osg::ref_ptr<osg::Geometry> fillGeometry = new osg::Geometry;
    fillGeometry->setVertexArray(fillVertices);
    fillGeometry->addPrimitiveSet(new osg::DrawArrays(osg::PrimitiveSet::POLYGON, 0, kDecalSegments));
    fillGeometry->setUseDisplayList(false);
    fillGeometry->setUseVertexBufferObjects(false);

    osg::StateSet* fillState = fillGeometry->getOrCreateStateSet();
    fillState->setMode(GL_LIGHTING, osg::StateAttribute::OFF);
    fillState->setMode(GL_BLEND, osg::StateAttribute::ON);
    fillState->setRenderingHint(osg::StateSet::TRANSPARENT_BIN);
    osg::ref_ptr<osg::Material> fillMaterial = new osg::Material;
    fillMaterial->setDiffuse(osg::Material::FRONT_AND_BACK, osg::Vec4(0.02f, 0.02f, 0.02f, 0.72f));
    fillState->setAttribute(fillMaterial, osg::StateAttribute::ON);
    fillState->setAttribute(new osg::PolygonOffset(-1.0f, -1.0f), osg::StateAttribute::ON);
    fillState->setMode(GL_POLYGON_OFFSET_FILL, osg::StateAttribute::ON);

    osg::ref_ptr<osg::Geode> geode = new osg::Geode;
    geode->addDrawable(fillGeometry);
    geode->addDrawable(rimGeometry);

    osg::ref_ptr<osg::MatrixTransform> transform = new osg::MatrixTransform;
    transform->setMatrix(matrixFromNormalAndPoint(record.localPoint, record.localAxis));
    transform->addChild(geode);
    return transform.release();
}

void RobotOsgVisualHoleManager::rebuildDecals(
    osg::Group* overlayRoot,
    const std::vector<RobotOsgVisualHoleRecord>& holes)
{
    if (!overlayRoot)
    {
        return;
    }

    overlayRoot->removeChildren(0, overlayRoot->getNumChildren());
    for (const RobotOsgVisualHoleRecord& record : holes)
    {
        if (osg::Node* decal = buildDecalNode(record))
        {
            overlayRoot->addChild(decal);
        }
    }
}

void RobotOsgVisualHoleManager::applyMeshHoleShader(
    osg::Node* meshNode,
    const std::vector<RobotOsgVisualHoleRecord>& holes)
{
    if (!meshNode)
    {
        return;
    }

    osg::StateSet* stateSet = meshNode->getOrCreateStateSet();
    if (holes.empty())
    {
        clearMeshHoleShaderState(stateSet);
        return;
    }

    osg::ref_ptr<osg::Image> holeImage = buildHoleDataImage(holes);
    if (!holeImage)
    {
        clearMeshHoleShaderState(stateSet);
        return;
    }

    osg::ref_ptr<osg::Program> program = new osg::Program;
    program->addShader(new osg::Shader(osg::Shader::VERTEX, kHoleVertexShader));
    program->addShader(new osg::Shader(osg::Shader::FRAGMENT, kHoleFragmentShader));
    stateSet->setAttributeAndModes(program, osg::StateAttribute::ON);

    osg::ref_ptr<osg::Texture2D> holeTexture = new osg::Texture2D;
    holeTexture->setImage(holeImage);
    holeTexture->setFilter(osg::Texture2D::MIN_FILTER, osg::Texture2D::NEAREST);
    holeTexture->setFilter(osg::Texture2D::MAG_FILTER, osg::Texture2D::NEAREST);
    holeTexture->setWrap(osg::Texture::WRAP_S, osg::Texture::CLAMP_TO_EDGE);
    holeTexture->setWrap(osg::Texture::WRAP_T, osg::Texture::CLAMP_TO_EDGE);
    holeTexture->setResizeNonPowerOfTwoHint(false);

    stateSet->setTextureAttributeAndModes(
        kHoleDataTextureUnit,
        holeTexture,
        osg::StateAttribute::ON);

    stateSet->addUniform(new osg::Uniform("uHoleCount", static_cast<int>(holes.size())));
    stateSet->addUniform(new osg::Uniform("uHoleData", kHoleDataTextureUnit));
}

void RobotOsgVisualHoleManager::rebuildModelOverlay(osg::MatrixTransform* wrapper)
{
    if (!wrapper)
    {
        return;
    }

    RobotOsgSceneModelData* modelData = RobotOsgSceneModelData::fromNode(wrapper);
    if (!modelData)
    {
        return;
    }

    const QString modelId = QString::fromUtf8(modelData->id().c_str());
    std::vector<RobotOsgVisualHoleRecord> holes;
    for (const auto& entry : modelHoles_)
    {
        if (entry.first == modelId)
        {
            holes = entry.second;
            break;
        }
    }

    osg::MatrixTransform* contentOffset = contentOffsetOf(wrapper);
    osg::Group* overlayRoot = ensureOverlayRoot(contentOffset);
    rebuildDecals(overlayRoot, holes);
    applyMeshHoleShader(meshNodeOf(contentOffset), holes);
}

bool RobotOsgVisualHoleManager::addHole(
    const QString& modelId,
    osg::MatrixTransform* wrapper,
    const RobotOsgVisualHoleRecord& record)
{
    if (modelId.isEmpty() || !wrapper || record.radius <= 1.0e-9 || record.depth <= 1.0e-9)
    {
        return false;
    }

    std::vector<RobotOsgVisualHoleRecord>& holes = holesForModel(modelId);
    holes.push_back(record);
    rebuildModelOverlay(wrapper);
    return true;
}

void RobotOsgVisualHoleManager::clearHoles(const QString& modelId, osg::MatrixTransform* wrapper)
{
    for (auto& entry : modelHoles_)
    {
        if (entry.first == modelId)
        {
            entry.second.clear();
            break;
        }
    }

    if (wrapper)
    {
        rebuildModelOverlay(wrapper);
    }
}

void RobotOsgVisualHoleManager::removeModel(const QString& modelId)
{
    modelHoles_.erase(
        std::remove_if(
            modelHoles_.begin(),
            modelHoles_.end(),
            [&modelId](const auto& entry) { return entry.first == modelId; }),
        modelHoles_.end());
}

void RobotOsgVisualHoleManager::clearAll()
{
    modelHoles_.clear();
}
