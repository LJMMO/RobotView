#include "ui/osg/RobotOsgArticulatedArmBuilder.h"

#include "device/RobotArmDevice.h"
#include "io/RobotOcctMeshCache.h"
#include "io/RobotAppLogger.h"
#include "io/RobotUrdfMeshScale.h"
#include "kinematics/RobotDhKinematics.h"
#include "kinematics/RobotUrdfKinematics.h"
#include "ui/osg/RobotOsgSceneUnits.h"
#include "ui/RobotOsgMeshBuilder.h"

#include <QFileInfo>
#include <QHash>

#include <algorithm>
#include <array>
#include <cmath>

#include <osg/Geode>
#include <osg/GL>
#include <osg/Group>
#include <osg/Material>
#include <osg/MatrixTransform>
#include <osg/NodeVisitor>
#include <osg/Shape>
#include <osg/Quat>
#include <osg/ShapeDrawable>
#include <osg/StateSet>

#include <QColor>

namespace
{
    // 统一细连杆半径（米）；关节球半径须大于连杆半径。
    constexpr float kUnifiedLinkRadiusM = 0.006f;
    constexpr float kJointSphereRadiusM = 0.012f;

    QString jointTypeLabel(RobotUrdfJointType type)
    {
        switch (type)
        {
        case RobotUrdfJointType::Fixed:
            return QStringLiteral("fixed");
        case RobotUrdfJointType::Revolute:
            return QStringLiteral("revolute");
        case RobotUrdfJointType::Continuous:
            return QStringLiteral("continuous");
        case RobotUrdfJointType::Prismatic:
            return QStringLiteral("prismatic");
        }
        return QStringLiteral("unknown");
    }

    QString formatTranslationMm(const RobotTransform3d& transform)
    {
        const auto translation = transform.translation();
        return QStringLiteral("(%1,%2,%3)mm")
            .arg(RobotOsgSceneUnits::metersToScene(translation[0]), 0, 'f', 2)
            .arg(RobotOsgSceneUnits::metersToScene(translation[1]), 0, 'f', 2)
            .arg(RobotOsgSceneUnits::metersToScene(translation[2]), 0, 'f', 2);
    }

    struct ArmSceneNodeStatsVisitor : osg::NodeVisitor
    {
        ArmSceneNodeStatsVisitor()
            : osg::NodeVisitor(osg::NodeVisitor::TRAVERSE_ALL_CHILDREN)
        {
        }

        void apply(osg::Node& node) override
        {
            ++totalNodes;
            if (dynamic_cast<osg::MatrixTransform*>(&node) != nullptr)
            {
                ++matrixTransforms;
            }
            if (dynamic_cast<osg::Geode*>(&node) != nullptr)
            {
                ++geodes;
            }
            traverse(node);
        }

        unsigned int totalNodes = 0;
        unsigned int matrixTransforms = 0;
        unsigned int geodes = 0;
    };

    unsigned int countSceneNodes(osg::Node* node, unsigned int* matrixTransforms, unsigned int* geodes)
    {
        if (!node)
        {
            if (matrixTransforms)
            {
                *matrixTransforms = 0;
            }
            if (geodes)
            {
                *geodes = 0;
            }
            return 0;
        }

        ArmSceneNodeStatsVisitor visitor;
        node->accept(visitor);
        if (matrixTransforms)
        {
            *matrixTransforms = visitor.matrixTransforms;
        }
        if (geodes)
        {
            *geodes = visitor.geodes;
        }
        return visitor.totalNodes;
    }
    RobotTransform3d transformUrdfMetersToSceneMm(const RobotTransform3d& transformInMeters)
    {
        const auto translation = transformInMeters.translation();
        return RobotTransform3d::fromRt(
            transformInMeters.rotation(),
            {
                RobotOsgSceneUnits::metersToScene(translation[0]),
                RobotOsgSceneUnits::metersToScene(translation[1]),
                RobotOsgSceneUnits::metersToScene(translation[2]),
            });
    }

    std::array<double, 3> meshScaleUrdfToSceneMm(const RobotArmLinkVisual& visual)
    {
        const auto urdfScale = RobotUrdfMeshScale::resolveMeshScaleToUrdfMeters(visual);
        return {
            urdfScale[0] * RobotOsgSceneUnits::kUnitsPerMeter,
            urdfScale[1] * RobotOsgSceneUnits::kUnitsPerMeter,
            urdfScale[2] * RobotOsgSceneUnits::kUnitsPerMeter,
        };
    }

    void configureLinkGeodeState(osg::Geode& geode)
    {
        osg::StateSet* stateSet = geode.getOrCreateStateSet();
        stateSet->setMode(GL_LIGHTING, osg::StateAttribute::ON);
        stateSet->setMode(GL_BLEND, osg::StateAttribute::OFF);
    }

    osg::Vec4 colorFromVisual(const RobotArmLinkVisual& visual, const osg::Vec4& fallback)
    {
        if (!visual.hasColor)
        {
            return fallback;
        }
        return osg::Vec4(
            static_cast<float>(visual.colorRgba[0]),
            static_cast<float>(visual.colorRgba[1]),
            static_cast<float>(visual.colorRgba[2]),
            static_cast<float>(visual.colorRgba[3]));
    }

    QColor qColorFromVisual(const RobotArmLinkVisual& visual)
    {
        if (!visual.hasColor)
        {
            return QColor();
        }
        return QColor::fromRgbF(
            visual.colorRgba[0],
            visual.colorRgba[1],
            visual.colorRgba[2],
            visual.colorRgba[3]);
    }

    osg::ref_ptr<osg::Geode> createCylinderGeode(float radius, float length, const osg::Vec4& color)
    {
        // ROS URDF：cylinder 沿局部 Z，原点在圆柱中心（±length/2），不是底面。
        osg::ref_ptr<osg::Cylinder> cylinder = new osg::Cylinder(
            osg::Vec3(0.0f, 0.0f, 0.0f),
            radius,
            length);
        osg::ref_ptr<osg::ShapeDrawable> drawable = new osg::ShapeDrawable(cylinder);
        drawable->setColor(color);

        osg::ref_ptr<osg::Geode> geode = new osg::Geode;
        geode->addDrawable(drawable);
        configureLinkGeodeState(*geode);

        osg::StateSet* stateSet = geode->getOrCreateStateSet();
        osg::ref_ptr<osg::Material> material = new osg::Material;
        material->setColorMode(osg::Material::OFF);
        material->setDiffuse(osg::Material::FRONT_AND_BACK, color);
        material->setAmbient(osg::Material::FRONT_AND_BACK, color * 0.45f);
        material->setSpecular(osg::Material::FRONT_AND_BACK, osg::Vec4(0.25f, 0.25f, 0.25f, 1.0f));
        material->setEmission(osg::Material::FRONT_AND_BACK, color * 0.06f);
        material->setShininess(osg::Material::FRONT_AND_BACK, 24.0f);
        stateSet->setAttributeAndModes(material.get(), osg::StateAttribute::ON);
        stateSet->setMode(GL_LIGHT_MODEL_TWO_SIDE, osg::StateAttribute::ON);
        return geode;
    }

    osg::ref_ptr<osg::Node> createMeshGeometryNode(
        const RobotArmLinkVisual& visual,
        const QString& linkNameForLog)
    {
        // 必须走 OCCT 网格管线（与 URDF scale / visual.origin 一致）。
        // 勿用 osgDB::readNodeFile 读 OBJ：坐标系/节点层级与关节树不对齐，会表现为连杆错位。
        RobotOcctMeshData mesh;
        std::string errorMessage;
        const std::string meshPath = visual.meshPath.toLocal8Bit().constData();
        if (!RobotOcctMeshCache::getOrLoad(meshPath, mesh, errorMessage))
        {
            RV_LOG_WARN(QStringLiteral("[ArmDiag] mesh 导入失败 link=%1 path=%2 err=%3")
                .arg(linkNameForLog)
                .arg(visual.meshPath)
                .arg(QString::fromStdString(errorMessage)));
            return nullptr;
        }

        const auto scale = meshScaleUrdfToSceneMm(visual);
        const QColor urdfColor = qColorFromVisual(visual);
        osg::ref_ptr<osg::Node> meshNode = buildOsgNodeFromOcctMesh(
            mesh,
            urdfColor.isValid() ? &urdfColor : nullptr,
            true);
        if (!meshNode)
        {
            RV_LOG_WARN(QStringLiteral("[ArmDiag] OSG mesh 节点为空 link=%1 path=%2 verts=%3 tris=%4")
                .arg(linkNameForLog)
                .arg(visual.meshPath)
                .arg(static_cast<qulonglong>(mesh.vertices.size() / 3))
                .arg(static_cast<qulonglong>(mesh.indices.size() / 3)));
            return nullptr;
        }

        RV_LOG_INFO(QStringLiteral("[ArmDiag] mesh OK link=%1 verts=%2 tris=%3 hasUrdfColor=%4 sceneScale=(%5,%6,%7)")
            .arg(linkNameForLog)
            .arg(static_cast<qulonglong>(mesh.vertices.size() / 3))
            .arg(static_cast<qulonglong>(mesh.indices.size() / 3))
            .arg(visual.hasColor ? QStringLiteral("true") : QStringLiteral("false"))
            .arg(scale[0], 0, 'g', 4)
            .arg(scale[1], 0, 'g', 4)
            .arg(scale[2], 0, 'g', 4));

        if (std::abs(scale[0] - 1.0) > 1.0e-6 ||
            std::abs(scale[1] - 1.0) > 1.0e-6 ||
            std::abs(scale[2] - 1.0) > 1.0e-6)
        {
            osg::ref_ptr<osg::MatrixTransform> meshScaleTransform = new osg::MatrixTransform;
            meshScaleTransform->setMatrix(osg::Matrix::scale(
                static_cast<float>(scale[0]),
                static_cast<float>(scale[1]),
                static_cast<float>(scale[2])));
            meshScaleTransform->addChild(meshNode);
            meshNode = meshScaleTransform;
        }

        return meshNode;
    }

    osg::ref_ptr<osg::Node> createMeshGeometryNode(const RobotArmLinkVisual& visual)
    {
        return createMeshGeometryNode(visual, visual.linkName);
    }

    osg::ref_ptr<osg::Node> createMeshVisualNode(const RobotArmLinkVisual& visual)
    {
        if (osg::ref_ptr<osg::Node> meshNode = createMeshGeometryNode(visual))
        {
            osg::ref_ptr<osg::MatrixTransform> visualTransform = new osg::MatrixTransform;
            visualTransform->setMatrix(
                RobotOsgArticulatedArmBuilder::toOsgMatrixSceneMm(visual.meshOrigin));
            visualTransform->addChild(meshNode);
            return visualTransform;
        }
        return nullptr;
    }

    const RobotArmLinkVisual* linkVisualForName(
        const RobotArmDevice& arm,
        const QString& linkName)
    {
        const QHash<QString, RobotArmLinkVisual>& linkVisuals = arm.urdfLinkVisuals();
        const auto visualIt = linkVisuals.constFind(linkName);
        if (visualIt != linkVisuals.constEnd())
        {
            return &(*visualIt);
        }
        for (auto it = linkVisuals.constBegin(); it != linkVisuals.constEnd(); ++it)
        {
            if (it.key().compare(linkName, Qt::CaseInsensitive) == 0)
            {
                return &(*it);
            }
        }
        if (linkName.compare(arm.urdfRootLinkName(), Qt::CaseInsensitive) == 0 &&
            arm.baseLinkVisual().hasRenderableGeometry())
        {
            return &arm.baseLinkVisual();
        }
        for (const RobotArmLinkVisual& visual : arm.linkVisuals())
        {
            if (visual.linkName.compare(linkName, Qt::CaseInsensitive) == 0 &&
                visual.hasRenderableGeometry())
            {
                return &visual;
            }
        }
        return nullptr;
    }

    osg::ref_ptr<osg::Node> createVisualFromLinkVisual(
        const RobotArmLinkVisual& visual,
        const osg::Vec4& fallbackColor,
        float fallbackLength,
        float fallbackRadius,
        const QString& linkNameForLog)
    {
        if (visual.hasMesh && QFileInfo::exists(visual.meshPath))
        {
            if (osg::ref_ptr<osg::Node> meshNode = createMeshVisualNode(visual))
            {
                RV_LOG_INFO(QStringLiteral("[ArmDiag] visual=mesh link=%1").arg(linkNameForLog));
                return meshNode;
            }
            RV_LOG_WARN(QStringLiteral("[ArmDiag] visual=mesh失败,改用圆柱 link=%1 path=%2")
                .arg(linkNameForLog, visual.meshPath));
        }
        else if (visual.hasMesh)
        {
            RV_LOG_WARN(QStringLiteral("[ArmDiag] mesh 文件不存在 link=%1 path=%2")
                .arg(linkNameForLog, visual.meshPath));
        }

        const float length = visual.lengthVisual > 0.0
            ? RobotOsgSceneUnits::metersToSceneF(static_cast<float>(visual.lengthVisual))
            : fallbackLength;
        const float radius = RobotOsgSceneUnits::metersToSceneF(kUnifiedLinkRadiusM);
        Q_UNUSED(fallbackRadius);

        RV_LOG_INFO(QStringLiteral("[ArmDiag] visual=cylinder link=%1 len=%2mm r=%3mm")
            .arg(linkNameForLog)
            .arg(length, 0, 'f', 2)
            .arg(radius, 0, 'f', 2));

        osg::ref_ptr<osg::MatrixTransform> visualTransform = new osg::MatrixTransform;
        visualTransform->setMatrix(RobotOsgArticulatedArmBuilder::toOsgMatrixSceneMm(visual.meshOrigin));
        visualTransform->addChild(createCylinderGeode(
            radius,
            length,
            colorFromVisual(visual, fallbackColor)));
        return visualTransform;
    }

    osg::ref_ptr<osg::Node> createVisualFromLinkVisual(
        const RobotArmLinkVisual& visual,
        const osg::Vec4& fallbackColor,
        float fallbackLength,
        float fallbackRadius)
    {
        return createVisualFromLinkVisual(
            visual,
            fallbackColor,
            fallbackLength,
            fallbackRadius,
            visual.linkName);
    }

    bool visualOriginHasMeshLocalRotation(const RobotTransform3d& meshOrigin)
    {
        const auto rot = meshOrigin.rotation();
        constexpr double kTol = 1.0e-5;
        return std::abs(rot[0] - 1.0) > kTol ||
               std::abs(rot[4] - 1.0) > kTol ||
               std::abs(rot[8] - 1.0) > kTol ||
               std::abs(rot[1]) > kTol ||
               std::abs(rot[2]) > kTol ||
               std::abs(rot[3]) > kTol ||
               std::abs(rot[5]) > kTol ||
               std::abs(rot[6]) > kTol ||
               std::abs(rot[7]) > kTol;
    }

    bool linkHasRenderableMesh(const RobotArmDevice& arm, const QString& linkName)
    {
        const RobotArmLinkVisual* visual = linkVisualForName(arm, linkName);
        return visual != nullptr && visual->hasMesh && QFileInfo::exists(visual->meshPath);
    }

    // 连杆骨节：仅无在无 mesh 的 URDF（圆柱骨架）；有 mesh 的工业机型不画，避免与实体重叠。
    void appendLinkBone(
        osg::Group* parentLinkFrame,
        const RobotTransform3d& jointOriginMeters,
        const osg::Vec4& color)
    {
        if (!parentLinkFrame)
        {
            return;
        }

        const auto translation = jointOriginMeters.translation();
        const double lengthM = std::sqrt(
            translation[0] * translation[0] +
            translation[1] * translation[1] +
            translation[2] * translation[2]);
        if (lengthM < 1.0e-6)
        {
            return;
        }

        const float length = RobotOsgSceneUnits::metersToSceneF(static_cast<float>(lengthM));
        const float radius = RobotOsgSceneUnits::metersToSceneF(kUnifiedLinkRadiusM);
        osg::Vec3 direction(
            static_cast<float>(translation[0]),
            static_cast<float>(translation[1]),
            static_cast<float>(translation[2]));
        direction.normalize();

        osg::Quat rotation;
        rotation.makeRotate(osg::Vec3(0.0f, 0.0f, 1.0f), direction);

        osg::ref_ptr<osg::MatrixTransform> boneTransform = new osg::MatrixTransform;
        boneTransform->setMatrix(
            osg::Matrix::rotate(rotation) *
            osg::Matrix::translate(direction * (length * 0.5f)));
        boneTransform->addChild(createCylinderGeode(radius, length, color));
        parentLinkFrame->addChild(boneTransform);
    }

    // 标准 URDF：parent * joint_origin * joint_motion * visual_origin * mesh
    void appendChildLinkVisual(
        osg::MatrixTransform* linkFrameMotion,
        const RobotUrdfJoint& sceneJoint,
        const RobotArmDevice& arm,
        const osg::Vec4& fallbackColor,
        float fallbackLength,
        float fallbackRadius)
    {
        if (!linkFrameMotion)
        {
            return;
        }

        const RobotArmLinkVisual* visual = linkVisualForName(arm, sceneJoint.childLink);
        if (!visual)
        {
            RV_LOG_WARN(QStringLiteral("[ArmDiag] 无 link visual joint=%1 child=%2")
                .arg(sceneJoint.name, sceneJoint.childLink));
            return;
        }

        // 有 mesh 时只挂 mesh；无 mesh 时用圆柱（半径已统一），骨节已由 appendLinkBone 绘制。
        if (visual->hasMesh && QFileInfo::exists(visual->meshPath))
        {
            linkFrameMotion->addChild(createVisualFromLinkVisual(
                *visual,
                fallbackColor,
                fallbackLength,
                fallbackRadius,
                sceneJoint.childLink));
            RV_LOG_INFO(QStringLiteral("[ArmDiag] standard visual 分支 joint=%1 link=%2 hasVisualRpy=%3")
                .arg(sceneJoint.name, sceneJoint.childLink)
                .arg(visualOriginHasMeshLocalRotation(visual->meshOrigin) ? QStringLiteral("true")
                                                                         : QStringLiteral("false")));
            return;
        }

        // 无 mesh：圆柱连杆已由关节骨节表达，避免与 URDF visual 圆柱重复叠画。
        Q_UNUSED(fallbackLength);
        Q_UNUSED(fallbackRadius);
    }

    osg::ref_ptr<osg::Geode> createSphereGeode(float radius, const osg::Vec4& color)
    {
        osg::ref_ptr<osg::Sphere> sphere = new osg::Sphere(osg::Vec3(0.0f, 0.0f, 0.0f), radius);
        osg::ref_ptr<osg::ShapeDrawable> drawable = new osg::ShapeDrawable(sphere);
        drawable->setColor(color);

        osg::ref_ptr<osg::Geode> geode = new osg::Geode;
        geode->addDrawable(drawable);
        configureLinkGeodeState(*geode);

        osg::StateSet* stateSet = geode->getOrCreateStateSet();
        osg::ref_ptr<osg::Material> material = new osg::Material;
        material->setColorMode(osg::Material::OFF);
        material->setDiffuse(osg::Material::FRONT_AND_BACK, color);
        material->setAmbient(osg::Material::FRONT_AND_BACK, color * 0.45f);
        material->setSpecular(osg::Material::FRONT_AND_BACK, osg::Vec4(0.3f, 0.3f, 0.3f, 1.0f));
        material->setEmission(osg::Material::FRONT_AND_BACK, color * 0.08f);
        material->setShininess(osg::Material::FRONT_AND_BACK, 36.0f);
        stateSet->setAttributeAndModes(material.get(), osg::StateAttribute::ON);
        stateSet->setMode(GL_LIGHT_MODEL_TWO_SIDE, osg::StateAttribute::ON);
        return geode;
    }

    // 连杆连接点：在关节原点放置球体（直径大于统一连杆直径）。
    void appendJointSphere(osg::Group* jointOriginFrame, const osg::Vec4& color)
    {
        if (!jointOriginFrame)
        {
            return;
        }
        const float radius = RobotOsgSceneUnits::metersToSceneF(kJointSphereRadiusM);
        jointOriginFrame->addChild(createSphereGeode(radius, color).get());
    }

    osg::Group* findLinkFrame(
        const QHash<QString, osg::Group*>& linkFrames,
        const QString& linkName)
    {
        const auto exact = linkFrames.constFind(linkName);
        if (exact != linkFrames.constEnd())
        {
            return exact.value();
        }
        for (auto it = linkFrames.constBegin(); it != linkFrames.constEnd(); ++it)
        {
            if (it.key().compare(linkName, Qt::CaseInsensitive) == 0)
            {
                return it.value();
            }
        }
        return nullptr;
    }

    osg::Vec4 colorForLinkIndex(size_t index, size_t total)
    {
        const float hue = static_cast<float>(index) / static_cast<float>(std::max<size_t>(1, total));
        return osg::Vec4(
            0.35f + 0.55f * hue,
            0.55f,
            0.95f - 0.45f * hue,
            1.0f);
    }

    void appendLinkVisuals(
        osg::Group* linkFrame,
        const RobotArmDevice& arm,
        const QString& linkName,
        const osg::Vec4& fallbackColor,
        float fallbackLength,
        float fallbackRadius)
    {
        if (!linkFrame)
        {
            RV_LOG_WARN(QStringLiteral("[ArmDiag] appendLinkVisuals: linkFrame 为空 link=%1").arg(linkName));
            return;
        }

        const RobotArmLinkVisual* visual = linkVisualForName(arm, linkName);
        if (!visual)
        {
            RV_LOG_WARN(QStringLiteral("[ArmDiag] appendLinkVisuals: 未找到 visual link=%1").arg(linkName));
            return;
        }

        linkFrame->addChild(createVisualFromLinkVisual(
            *visual,
            fallbackColor,
            fallbackLength,
            fallbackRadius,
            linkName));
        RV_LOG_INFO(QStringLiteral("[ArmDiag] appendLinkVisuals OK link=%1").arg(linkName));
    }

    size_t actuatedJointIndexByName(const RobotArmDevice& arm, const QString& jointName)
    {
        const auto& urdfJoints = arm.urdfJoints();
        for (size_t index = 0; index < urdfJoints.size(); ++index)
        {
            if (urdfJoints[index].name == jointName)
            {
                return index;
            }
        }
        return urdfJoints.size();
    }

    RobotOsgArticulatedArmHandles buildUrdfHierarchy(const RobotArmDevice& arm)
    {
        RobotOsgArticulatedArmHandles handles;
        handles.root = new osg::Group;
        handles.root->setName(QStringLiteral("RobotArm_%1").arg(arm.id()).toStdString());
        handles.usesUrdfJointTree = true;
        handles.linkTransforms.reserve(arm.urdfJoints().size());

        const QString rootLinkName = arm.urdfRootLinkName();
        const osg::Vec4 rootColor(0.45f, 0.45f, 0.48f, 1.0f);
        const osg::Vec4 boneColor(0.55f, 0.58f, 0.62f, 1.0f);
        const osg::Vec4 jointSphereColor(0.85f, 0.55f, 0.18f, 1.0f);
        const float unifiedRadiusScene = RobotOsgSceneUnits::metersToSceneF(kUnifiedLinkRadiusM);

        RV_LOG_INFO(QStringLiteral("[ArmDiag] ===== OSG 场景构建(URDF) ====="));
        RV_LOG_INFO(QStringLiteral("[ArmDiag] arm=%1 rootLink=%2 urdfJoints=%3")
            .arg(arm.name(), rootLinkName)
            .arg(arm.urdfJoints().size()));

        if (rootLinkName.isEmpty())
        {
            RV_LOG_WARN(QStringLiteral("[ArmDiag] rootLinkName 为空，未构建关节链"));
        }
        else
        {
            const auto& sceneJoints = !arm.urdfSceneJoints().empty()
                ? arm.urdfSceneJoints()
                : arm.urdfJoints();
            const auto& jointValues = arm.jointValues();

            RV_LOG_INFO(QStringLiteral("[ArmDiag] 使用 %1 关节表, sceneJoints=%2 linkRadius=%3mm sphereRadius=%4mm")
                .arg(!arm.urdfSceneJoints().empty()
                    ? QStringLiteral("urdfSceneJoints")
                    : QStringLiteral("urdfJoints(fallback)"))
                .arg(sceneJoints.size())
                .arg(RobotOsgSceneUnits::metersToScene(kUnifiedLinkRadiusM), 0, 'f', 2)
                .arg(RobotOsgSceneUnits::metersToScene(kJointSphereRadiusM), 0, 'f', 2));

            // 基座：有 mesh 显示 mesh；无 mesh 时用短圆柱（半径统一）。
            const RobotArmLinkVisual* rootVisual = linkVisualForName(arm, rootLinkName);
            if (rootVisual && rootVisual->hasMesh && QFileInfo::exists(rootVisual->meshPath))
            {
                appendLinkVisuals(
                    handles.root.get(),
                    arm,
                    rootLinkName,
                    rootColor,
                    RobotOsgSceneUnits::metersToSceneF(0.10f),
                    unifiedRadiusScene);
            }
            else if (rootVisual)
            {
                appendLinkVisuals(
                    handles.root.get(),
                    arm,
                    rootLinkName,
                    rootColor,
                    RobotOsgSceneUnits::metersToSceneF(0.10f),
                    unifiedRadiusScene);
            }

            QHash<QString, osg::Group*> linkFrames;
            linkFrames.insert(rootLinkName, handles.root.get());

            for (const RobotUrdfJoint& sceneJoint : sceneJoints)
            {
                osg::Group* parentFrame = findLinkFrame(linkFrames, sceneJoint.parentLink);
                if (!parentFrame)
                {
                    RV_LOG_WARN(QStringLiteral("[ArmDiag] 找不到父连杆框架 joint=%1 parent=%2，跳过")
                        .arg(sceneJoint.name, sceneJoint.parentLink));
                    continue;
                }

                const bool childHasMesh = linkHasRenderableMesh(arm, sceneJoint.childLink);
                // 子连杆已有 mesh 时只显示实体模型，不再叠画骨节圆柱与连接球。
                if (!childHasMesh)
                {
                    appendLinkBone(parentFrame, sceneJoint.origin, boneColor);
                }

                osg::ref_ptr<osg::MatrixTransform> fixedOriginTransform = new osg::MatrixTransform;
                fixedOriginTransform->setMatrix(
                    RobotOsgArticulatedArmBuilder::toOsgMatrixSceneMm(sceneJoint.origin));
                parentFrame->addChild(fixedOriginTransform);
                if (!childHasMesh)
                {
                    appendJointSphere(fixedOriginTransform.get(), jointSphereColor);
                }

                if (sceneJoint.type == RobotUrdfJointType::Fixed || !sceneJoint.isActuated())
                {
                    if (!sceneJoint.isActuated() && sceneJoint.type != RobotUrdfJointType::Fixed)
                    {
                        RV_LOG_INFO(QStringLiteral("[ArmDiag] 非驱动关节按 fixed 挂载 %1 type=%2")
                            .arg(sceneJoint.name, jointTypeLabel(sceneJoint.type)));
                    }
                    else
                    {
                        RV_LOG_INFO(QStringLiteral("[ArmDiag] 关节 fixed %1 %2→%3 origin=%4")
                            .arg(sceneJoint.name, sceneJoint.parentLink, sceneJoint.childLink)
                            .arg(formatTranslationMm(sceneJoint.origin)));
                    }

                    osg::ref_ptr<osg::Group> childLinkFrame = new osg::Group;
                    fixedOriginTransform->addChild(childLinkFrame);

                    const RobotArmLinkVisual* childVisual = linkVisualForName(arm, sceneJoint.childLink);
                    if (childVisual && childVisual->hasMesh && QFileInfo::exists(childVisual->meshPath))
                    {
                        childLinkFrame->addChild(createVisualFromLinkVisual(
                            *childVisual,
                            rootColor,
                            RobotOsgSceneUnits::metersToSceneF(0.08f),
                            unifiedRadiusScene,
                            sceneJoint.childLink));
                    }

                    linkFrames.insert(sceneJoint.childLink, childLinkFrame.get());
                    continue;
                }

                const size_t actuatedIndex = actuatedJointIndexByName(arm, sceneJoint.name);
                if (actuatedIndex >= arm.urdfJoints().size())
                {
                    RV_LOG_WARN(QStringLiteral("[ArmDiag] FK 中无此关节 %1，按固定原点挂载以保持链连续")
                        .arg(sceneJoint.name));
                    osg::ref_ptr<osg::Group> childLinkFrame = new osg::Group;
                    fixedOriginTransform->addChild(childLinkFrame);
                    linkFrames.insert(sceneJoint.childLink, childLinkFrame.get());
                    continue;
                }

                const double jointValue =
                    actuatedIndex < jointValues.size() ? jointValues[actuatedIndex] : 0.0;

                RV_LOG_INFO(QStringLiteral("[ArmDiag] 关节[%1] %2 %3→%4 origin=%5 q=%6")
                    .arg(actuatedIndex)
                    .arg(sceneJoint.name)
                    .arg(sceneJoint.parentLink)
                    .arg(sceneJoint.childLink)
                    .arg(formatTranslationMm(sceneJoint.origin))
                    .arg(jointValue, 0, 'f', 4));

                osg::ref_ptr<osg::MatrixTransform> linkFrameMotion = new osg::MatrixTransform;
                linkFrameMotion->setMatrix(
                    RobotOsgArticulatedArmBuilder::toOsgJointMotionMatrix(sceneJoint, jointValue));
                fixedOriginTransform->addChild(linkFrameMotion);

                appendChildLinkVisual(
                    linkFrameMotion.get(),
                    sceneJoint,
                    arm,
                    rootColor,
                    RobotOsgSceneUnits::metersToSceneF(0.08f),
                    unifiedRadiusScene);

                handles.linkTransforms.push_back(linkFrameMotion);
                linkFrames.insert(sceneJoint.childLink, linkFrameMotion.get());
            }
        }

        handles.root->setCullingActive(false);
        handles.displayRoot = new osg::MatrixTransform;
        handles.displayRoot->setCullingActive(false);
        handles.displayRoot->addChild(handles.root);

        unsigned int matrixCount = 0;
        unsigned int geodeCount = 0;
        const unsigned int nodeCount = countSceneNodes(handles.root.get(), &matrixCount, &geodeCount);
        RV_LOG_INFO(QStringLiteral("[ArmDiag] 构建完成 linkTransforms=%1 节点=%2 MatrixTransform=%3 Geode=%4")
            .arg(handles.linkTransforms.size())
            .arg(nodeCount)
            .arg(matrixCount)
            .arg(geodeCount));
        RV_LOG_INFO(QStringLiteral("[ArmDiag] ===== OSG 场景构建结束 ====="));
        return handles;
    }

    RobotOsgArticulatedArmHandles buildHierarchy(
        const RobotArmDevice& arm,
        const std::vector<RobotTransform3d>& localJointTransforms)
    {
        if (arm.usesUrdfKinematics() && !arm.urdfRootLinkName().isEmpty())
        {
            return buildUrdfHierarchy(arm);
        }

        RV_LOG_INFO(QStringLiteral("[ArmDiag] ===== OSG 场景构建(DH 路径) ====="));
        RV_LOG_INFO(QStringLiteral("[ArmDiag] usesUrdf=%1 rootLink=%2 jointCount=%3")
            .arg(arm.usesUrdfKinematics() ? 1 : 0)
            .arg(arm.urdfRootLinkName())
            .arg(localJointTransforms.size()));

        RobotOsgArticulatedArmHandles handles;
        handles.root = new osg::Group;
        handles.root->setName(QStringLiteral("RobotArm_%1").arg(arm.id()).toStdString());
        handles.usesUrdfJointTree = false;

        const size_t jointCount = localJointTransforms.size();
        handles.linkTransforms.reserve(jointCount);

        if (arm.baseLinkVisual().hasRenderableGeometry())
        {
            handles.root->addChild(createVisualFromLinkVisual(
                arm.baseLinkVisual(),
                osg::Vec4(0.45f, 0.45f, 0.48f, 1.0f),
                RobotOsgSceneUnits::metersToSceneF(0.10f),
                RobotOsgSceneUnits::metersToSceneF(0.05f)));
        }

        osg::ref_ptr<osg::MatrixTransform> parentAttachPoint;
        const auto& linkVisuals = arm.linkVisuals();

        for (size_t index = 0; index < jointCount; ++index)
        {
            const osg::Vec4 linkColor = colorForLinkIndex(index, jointCount);
            const RobotArmLinkVisual visual =
                index < linkVisuals.size() ? linkVisuals[index] : RobotArmLinkVisual{};

            const float fallbackLength = static_cast<float>(index < arm.joints().size()
                ? RobotOsgSceneUnits::metersToScene(std::max(0.05, arm.joints()[index].lengthVisual))
                : RobotOsgSceneUnits::metersToScene(0.08));

            osg::ref_ptr<osg::MatrixTransform> motionTransform = new osg::MatrixTransform;
            motionTransform->setMatrix(
                RobotOsgArticulatedArmBuilder::toOsgMatrixSceneMm(localJointTransforms[index]));

            motionTransform->addChild(createVisualFromLinkVisual(
                visual,
                linkColor,
                fallbackLength,
                RobotOsgSceneUnits::metersToSceneF(kUnifiedLinkRadiusM)));

            if (parentAttachPoint)
            {
                parentAttachPoint->addChild(motionTransform);
            }
            else
            {
                handles.root->addChild(motionTransform);
            }

            appendJointSphere(motionTransform.get(), linkColor);

            parentAttachPoint = motionTransform;
            handles.linkTransforms.push_back(motionTransform);
        }

        handles.root->setCullingActive(false);
        handles.displayRoot = new osg::MatrixTransform;
        handles.displayRoot->setCullingActive(false);
        handles.displayRoot->addChild(handles.root);

        unsigned int matrixCount = 0;
        unsigned int geodeCount = 0;
        const unsigned int nodeCount = countSceneNodes(handles.root.get(), &matrixCount, &geodeCount);
        RV_LOG_INFO(QStringLiteral("[ArmDiag] DH 构建完成 linkTransforms=%1 节点=%2 Geode=%3")
            .arg(handles.linkTransforms.size())
            .arg(nodeCount)
            .arg(geodeCount));
        RV_LOG_INFO(QStringLiteral("[ArmDiag] ===== OSG 场景构建结束 ====="));
        return handles;
    }

    std::vector<RobotTransform3d> localJointTransformsForArm(const RobotArmDevice& arm)
    {
        std::vector<RobotTransform3d> localTransforms;
        const auto& jointValues = arm.jointValues();
        if (arm.usesUrdfKinematics())
        {
            localTransforms.reserve(arm.urdfJoints().size());
            for (size_t index = 0; index < arm.urdfJoints().size(); ++index)
            {
                const double value = index < jointValues.size() ? jointValues[index] : 0.0;
                localTransforms.push_back(
                    RobotUrdfKinematics::jointTotalTransform(arm.urdfJoints()[index], value));
            }
        }
        else
        {
            localTransforms.reserve(arm.joints().size());
            for (size_t index = 0; index < arm.joints().size(); ++index)
            {
                const double value = index < jointValues.size() ? jointValues[index] : 0.0;
                localTransforms.push_back(
                    RobotDhKinematics::dhTransform(arm.joints()[index], value));
            }
        }
        return localTransforms;
    }
}

osg::Matrix RobotOsgArticulatedArmBuilder::toOsgMatrix(const RobotTransform3d& transform)
{
    // RobotTransform3d 为行主序 4x4（平移在列 3: m[3],m[7],m[11]）。
    // OSG Matrix 构造函数按行填充，但 preMult/postMult 与 OpenGL 一致，平移在 _mat[3][0..2]。
    // 因此需转置 3x3 旋转并把平移放到第 4 行，不能直接按行拷贝。
    const auto matrix = transform.matrix();
    return osg::Matrix(
        matrix[0], matrix[4], matrix[8], matrix[12],
        matrix[1], matrix[5], matrix[9], matrix[13],
        matrix[2], matrix[6], matrix[10], matrix[14],
        matrix[3], matrix[7], matrix[11], matrix[15]);
}

osg::Matrix RobotOsgArticulatedArmBuilder::toOsgMatrixSceneMm(const RobotTransform3d& transformInMeters)
{
    return toOsgMatrix(transformUrdfMetersToSceneMm(transformInMeters));
}

osg::Matrix RobotOsgArticulatedArmBuilder::toOsgJointMotionMatrix(
    const RobotUrdfJoint& joint,
    double jointValue)
{
    return toOsgMatrixSceneMm(RobotUrdfKinematics::jointMotionTransform(joint, jointValue));
}

osg::Matrix RobotOsgArticulatedArmBuilder::toOsgJointTotalMatrix(
    const RobotUrdfJoint& joint,
    double jointValue)
{
    return toOsgMatrixSceneMm(RobotUrdfKinematics::jointTotalTransform(joint, jointValue));
}

RobotOsgArticulatedArmHandles RobotOsgArticulatedArmBuilder::build(const RobotArmDevice& arm)
{
    return build(arm, localJointTransformsForArm(arm));
}

RobotOsgArticulatedArmHandles RobotOsgArticulatedArmBuilder::build(
    const RobotArmDevice& arm,
    const std::vector<RobotTransform3d>& linkTransforms)
{
    return buildHierarchy(arm, linkTransforms);
}

void RobotOsgArticulatedArmBuilder::updateLinkTransforms(
    const RobotOsgArticulatedArmHandles& handles,
    const std::vector<RobotTransform3d>& linkTransforms)
{
    const size_t count = std::min(handles.linkTransforms.size(), linkTransforms.size());
    for (size_t index = 0; index < count; ++index)
    {
        handles.linkTransforms[index]->setMatrix(toOsgMatrixSceneMm(linkTransforms[index]));
    }
}

void RobotOsgArticulatedArmBuilder::updateLinkTransforms(
    const RobotOsgArticulatedArmHandles& handles,
    const RobotArmDevice& arm)
{
    if (handles.displayRoot)
    {
        // 全局基座位姿（手眼对齐等）同步到世界空间根，驱动本体附着罗盘跟随。
        handles.displayRoot->setMatrix(toOsgMatrixSceneMm(arm.baseTransformInWorld()));
    }

    if (handles.usesUrdfJointTree)
    {
        const auto& urdfJoints = arm.urdfJoints();
        const auto& sceneJoints = !arm.urdfSceneJoints().empty()
            ? arm.urdfSceneJoints()
            : urdfJoints;
        const auto& jointValues = arm.jointValues();

        QHash<QString, const RobotUrdfJoint*> sceneJointByName;
        for (const RobotUrdfJoint& sceneJoint : sceneJoints)
        {
            sceneJointByName.insert(sceneJoint.name, &sceneJoint);
        }

        const size_t count = std::min(handles.linkTransforms.size(), urdfJoints.size());
        for (size_t index = 0; index < count; ++index)
        {
            const double value = index < jointValues.size() ? jointValues[index] : 0.0;
            const RobotUrdfJoint& kinJoint = urdfJoints[index];
            const RobotUrdfJoint* sceneJoint = sceneJointByName.value(kinJoint.name, nullptr);
            const RobotUrdfJoint& motionJoint = sceneJoint != nullptr ? *sceneJoint : kinJoint;
            handles.linkTransforms[index]->setMatrix(toOsgJointMotionMatrix(motionJoint, value));
        }
        return;
    }

    updateLinkTransforms(handles, localJointTransformsForArm(arm));
}
