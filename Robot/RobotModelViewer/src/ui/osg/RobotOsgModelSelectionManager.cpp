#include "ui/osg/RobotOsgModelSelectionManager.h"

#include "ui/osg/RobotOsgSceneModelData.h"
#include "ui/osg/RobotOsgViewProjection.h"

#include <algorithm>
#include <cmath>

#include <osg/Material>
#include <osg/PolygonOffset>
#include <osgUtil/LineSegmentIntersector>
#include <osgViewer/Viewer>

namespace
{
constexpr float kPickSampleOffsets[] = {0.0f, -2.0f, 2.0f};
constexpr const char* kPickProxyGeodeName = "RobotSceneModelPickProxy";
constexpr double kRotateRadiansPerPixel = 0.01;

bool isPickProxyIntersection(const osgUtil::LineSegmentIntersector::Intersection& intersection)
{
    for (osg::Node* node : intersection.nodePath)
    {
        if (node && node->getName() == kPickProxyGeodeName)
        {
            return true;
        }
    }
    return false;
}

osg::Vec3d matrixAxisWorld(const osg::Matrixd& matrix, int axisIndex)
{
    // OSG 用行向量约定：局部轴 = transform3x3(e_i, M)（即 3x3 的行），不是列。
    osg::Vec3d local(0.0, 0.0, 0.0);
    if (axisIndex >= 0 && axisIndex <= 2)
    {
        local[axisIndex] = 1.0;
    }
    else
    {
        local.z() = 1.0;
    }
    osg::Vec3d axis = osg::Matrixd::transform3x3(local, matrix);
    if (axis.length2() < 1e-12)
    {
        return local;
    }
    axis.normalize();
    return axis;
}

RobotOsgModelSelectionManager::PickHit pickNodePath(
    osgViewer::Viewer* viewer,
    osg::Camera* camera,
    const osg::NodePath& nodePath,
    float sampleX,
    float sampleY,
    bool preferCompass)
{
    RobotOsgModelSelectionManager::PickHit hit;
    if (!viewer || nodePath.empty())
    {
        return hit;
    }

    osgUtil::LineSegmentIntersector::Intersections intersections;
    if (!viewer->computeIntersections(
            camera,
            osgUtil::Intersector::WINDOW,
            sampleX,
            sampleY,
            nodePath,
            intersections))
    {
        return hit;
    }

    for (const auto& intersection : intersections)
    {
        if (isPickProxyIntersection(intersection))
        {
            continue;
        }

        const RobotBodyFrameCompassPart compassPart =
            robotBodyFrameCompassPartFromNodePath(intersection.nodePath);
        RobotOsgSceneModelData* modelData = RobotOsgSceneModelData::findInNodePath(intersection.nodePath);

        if (preferCompass && compassPart != RobotBodyFrameCompassPart::None && modelData)
        {
            hit.target = RobotOsgModelSelectionManager::PickTarget::Model;
            hit.modelData = modelData;
            hit.compassPart = compassPart;
            return hit;
        }

        if (!preferCompass && modelData && compassPart == RobotBodyFrameCompassPart::None)
        {
            hit.target = RobotOsgModelSelectionManager::PickTarget::Model;
            hit.modelData = modelData;
            hit.compassPart = RobotBodyFrameCompassPart::None;
            return hit;
        }

        if (!preferCompass && modelData)
        {
            hit.target = RobotOsgModelSelectionManager::PickTarget::Model;
            hit.modelData = modelData;
            hit.compassPart = compassPart;
            return hit;
        }
    }

    if (!preferCompass)
    {
        for (const auto& intersection : intersections)
        {
            if (isPickProxyIntersection(intersection))
            {
                continue;
            }

            if (RobotOsgSceneModelData* modelData =
                    RobotOsgSceneModelData::findInNodePath(intersection.nodePath))
            {
                hit.target = RobotOsgModelSelectionManager::PickTarget::Model;
                hit.modelData = modelData;
                hit.compassPart = robotBodyFrameCompassPartFromNodePath(intersection.nodePath);
                return hit;
            }
        }

        // 回退：拾取代理包围盒。点云 GL_POINTS 很难命中，代理此前被跳过导致无法选中/出罗盘。
        for (const auto& intersection : intersections)
        {
            if (!isPickProxyIntersection(intersection))
            {
                continue;
            }

            if (RobotOsgSceneModelData* modelData =
                    RobotOsgSceneModelData::findInNodePath(intersection.nodePath))
            {
                hit.target = RobotOsgModelSelectionManager::PickTarget::Model;
                hit.modelData = modelData;
                hit.compassPart = RobotBodyFrameCompassPart::None;
                return hit;
            }
        }
    }

    return hit;
}
} // namespace

void RobotOsgModelSelectionManager::setViewer(osgViewer::Viewer* viewer)
{
    viewer_ = viewer;
}

void RobotOsgModelSelectionManager::setContentRoot(osg::Group* contentRoot)
{
    contentRoot_ = contentRoot;
}

void RobotOsgModelSelectionManager::setCompassAttachParentResolver(CompassAttachParentResolver resolver)
{
    compassAttachParentResolver_ = std::move(resolver);
}

void RobotOsgModelSelectionManager::setInteractionEnabled(bool enabled)
{
    interactionEnabled_ = enabled;
    if (!enabled)
    {
        clearSelection();
    }
}

float RobotOsgModelSelectionManager::windowYFromQt(int widgetHeight, int qtY) const
{
    return static_cast<float>(std::max(widgetHeight - qtY - 1, 0));
}

osg::Group* RobotOsgModelSelectionManager::resolveCompassAttachParent() const
{
    if (!selectedTransform_)
    {
        return nullptr;
    }

    if (compassAttachParentResolver_)
    {
        if (osg::Group* resolved =
                compassAttachParentResolver_(selectedModel_.get(), selectedTransform_.get()))
        {
            return resolved;
        }
    }

    return selectedTransform_.get();
}

osg::Matrixd RobotOsgModelSelectionManager::compassWorldMatrix() const
{
    if (compassAttachParent_)
    {
        const osg::MatrixList matrices = compassAttachParent_->getWorldMatrices();
        if (!matrices.empty())
        {
            return matrices.front();
        }
    }

    if (selectedTransform_)
    {
        return selectedTransform_->getMatrix();
    }

    return osg::Matrixd::identity();
}

void RobotOsgModelSelectionManager::hideBodyFrameCompass()
{
    if (compassAttachParent_)
    {
        detachBodyFrameCompass(compassAttachParent_.get());
        compassAttachParent_ = nullptr;
    }
}

void RobotOsgModelSelectionManager::showBodyFrameCompass()
{
    hideBodyFrameCompass();
    if (!selectedModel_ || !selectedTransform_)
    {
        return;
    }

    osg::Group* parent = resolveCompassAttachParent();
    if (!parent)
    {
        return;
    }

    compassAttachParent_ = parent;
    attachBodyFrameCompass(
        parent,
        robotBodyFrameCompassAxisLengthFromBounds(selectedModel_->bounds()));
}

RobotOsgModelSelectionManager::PickHit RobotOsgModelSelectionManager::pickAt(
    int x,
    int y,
    int widgetHeight) const
{
    PickHit hit;
    if (!interactionEnabled_ || !viewer_ || !contentRoot_ || contentRoot_->getNumChildren() == 0)
    {
        return hit;
    }

    osg::Camera* camera = viewer_->getCamera();
    const float baseX = static_cast<float>(x);
    const float baseY = windowYFromQt(widgetHeight, y);

    osg::NodePath contentPath;
    if (osg::Group* sceneRoot = dynamic_cast<osg::Group*>(viewer_->getSceneData()))
    {
        contentPath.push_back(sceneRoot);
    }
    contentPath.push_back(contentRoot_.get());

    for (float offsetY : kPickSampleOffsets)
    {
        for (float offsetX : kPickSampleOffsets)
        {
            PickHit sampleHit =
                pickNodePath(viewer_, camera, contentPath, baseX + offsetX, baseY + offsetY, true);
            if (sampleHit.compassPart != RobotBodyFrameCompassPart::None)
            {
                return sampleHit;
            }
        }
    }

    for (float offsetY : kPickSampleOffsets)
    {
        for (float offsetX : kPickSampleOffsets)
        {
            PickHit sampleHit =
                pickNodePath(viewer_, camera, contentPath, baseX + offsetX, baseY + offsetY, false);
            if (sampleHit.target != PickTarget::None)
            {
                return sampleHit;
            }
        }
    }

    return hit;
}

void RobotOsgModelSelectionManager::selectModel(RobotOsgSceneModelData* modelData, osg::MatrixTransform* transform)
{
    if (!interactionEnabled_)
    {
        return;
    }

    if (selectedModel_ == modelData && selectedTransform_ == transform)
    {
        if (modelData && !findBodyFrameCompass(compassAttachParent_.get()))
        {
            showBodyFrameCompass();
        }
        return;
    }

    applyHighlight(false);
    hideBodyFrameCompass();
    selectedModel_ = modelData;
    selectedTransform_ = transform;

    if (modelData)
    {
        modelData->attachTransform(transform);
        modelData->syncFromMatrix();
    }

    applyHighlight(true);
    showBodyFrameCompass();
}

void RobotOsgModelSelectionManager::clearSelection()
{
    if (compassCaptureActive_)
    {
        compassCaptureActive_ = false;
        compassDragMode_ = CompassDragMode::None;
        compassRotateUseScreenAngle_ = false;
    }

    applyHighlight(false);
    hideBodyFrameCompass();
    selectedModel_ = nullptr;
    selectedTransform_ = nullptr;
}

void RobotOsgModelSelectionManager::applyHighlight(bool highlighted)
{
    if (!selectedTransform_)
    {
        return;
    }

    osg::Node* highlightNode = nullptr;
    for (unsigned int i = 0; i < selectedTransform_->getNumChildren(); ++i)
    {
        osg::Node* child = selectedTransform_->getChild(i);
        if (!child || child->getName() == kRobotBodyFrameCompassNodeName)
        {
            continue;
        }
        highlightNode = child;
        break;
    }

    if (!highlightNode)
    {
        highlightNode = selectedTransform_.get();
    }

    auto* highlightTransform = dynamic_cast<osg::MatrixTransform*>(highlightNode);
    osg::StateSet* stateSet = highlightNode->getOrCreateStateSet();
    if (highlighted)
    {
        if (!savedHighlightStateSet_)
        {
            savedHighlightStateSet_ = new osg::StateSet(*stateSet);
        }

        osg::ref_ptr<osg::Material> material = new osg::Material;
        material->setAmbient(osg::Material::FRONT_AND_BACK, osg::Vec4(0.15f, 0.25f, 0.45f, 1.0f));
        material->setDiffuse(osg::Material::FRONT_AND_BACK, osg::Vec4(0.55f, 0.72f, 0.95f, 1.0f));
        material->setEmission(osg::Material::FRONT_AND_BACK, osg::Vec4(0.12f, 0.22f, 0.38f, 1.0f));
        material->setSpecular(osg::Material::FRONT_AND_BACK, osg::Vec4(0.35f, 0.35f, 0.35f, 1.0f));
        material->setShininess(osg::Material::FRONT_AND_BACK, 48.0f);
        stateSet->setAttribute(material, osg::StateAttribute::ON | osg::StateAttribute::OVERRIDE);

        osg::ref_ptr<osg::PolygonOffset> polygonOffset = new osg::PolygonOffset(-1.0f, -1.0f);
        stateSet->setAttribute(polygonOffset, osg::StateAttribute::ON | osg::StateAttribute::OVERRIDE);
    }
    else if (savedHighlightStateSet_)
    {
        highlightNode->setStateSet(savedHighlightStateSet_);
        savedHighlightStateSet_ = nullptr;
    }
    else
    {
        highlightNode->setStateSet(nullptr);
    }

    (void)highlightTransform;
}

void RobotOsgModelSelectionManager::setModelTransformSyncHandler(
    const std::function<void(RobotOsgSceneModelData*)>& handler)
{
    transformSyncHandler_ = handler;
}

void RobotOsgModelSelectionManager::setModelPosition(const osg::Vec3d& position)
{
    if (!selectedModel_)
    {
        return;
    }

    selectedModel_->setPosition(position);
}

void RobotOsgModelSelectionManager::setModelRotation(const osg::Vec3d& rotation)
{
    if (!selectedModel_)
    {
        return;
    }

    selectedModel_->setRotation(rotation);
}

RobotOsgModelInfo RobotOsgModelSelectionManager::selectedModelInfo() const
{
    if (!selectedModel_)
    {
        return RobotOsgModelInfo::empty();
    }

    return selectedModel_->toModelInfo();
}

void RobotOsgModelSelectionManager::applyCompassMatrix(const osg::Matrixd& matrix)
{
    if (!selectedModel_)
    {
        return;
    }

    // 罗盘操作只写场景矩阵，禁止经欧拉 apply 回写（否则会瞬移）。
    selectedModel_->setTransformMatrix(matrix);
}

bool RobotOsgModelSelectionManager::beginCompassDrag(
    RobotBodyFrameCompassPart part,
    int x,
    int y,
    int widgetHeight)
{
    if (!selectedTransform_ || !selectedModel_ || !viewer_ || !viewer_->getCamera())
    {
        return false;
    }

    // 以当前场景矩阵为基准；规范成 OSG 的 R*T，避免旧的 T*R 乘积弄乱平移。
    const osg::Matrixd rawMatrix = selectedTransform_->getMatrix();
    compassStartPosition_ = rawMatrix.getTrans();
    compassStartRotation_.makeIdentity();
    compassStartRotation_.setRotate(rawMatrix.getRotate());
    compassStartMatrix_ =
        compassStartRotation_ * osg::Matrixd::translate(compassStartPosition_);
    compassOriginWorld_ = compassStartPosition_;
    compassStartWindowX_ = static_cast<float>(x);
    compassStartWindowY_ = windowYFromQt(widgetHeight, y);
    compassRotateUseScreenAngle_ = false;

    if (isBodyFrameCompassRotationPart(part))
    {
        const int axisIndex = bodyFrameCompassRotationAxisIndex(part);
        if (axisIndex < 0)
        {
            return false;
        }

        compassDragMode_ = CompassDragMode::RotateAxis;
        compassRotateAxisIndex_ = axisIndex;
        compassAxisWorld_ = matrixAxisWorld(compassStartMatrix_, axisIndex);

        RobotOsgWorldRay ray;
        if (computeWindowRay(viewer_->getCamera(), compassStartWindowX_, compassStartWindowY_, ray) &&
            intersectRayPlane(ray, compassOriginWorld_, compassAxisWorld_, compassStartPlaneHit_))
        {
            osg::Vec3d radial = compassStartPlaneHit_ - compassOriginWorld_;
            radial = radial - compassAxisWorld_ * (radial * compassAxisWorld_);
            if (radial.length2() >= 1e-8)
            {
                compassCaptureActive_ = true;
                return true;
            }
        }

        // 视线几乎平行旋转平面时，退化为屏幕水平位移转角
        compassRotateUseScreenAngle_ = true;
        compassCaptureActive_ = true;
        return true;
    }

    int axisIndex = 0;
    if (part == RobotBodyFrameCompassPart::AxisY)
    {
        axisIndex = 1;
    }
    else if (part == RobotBodyFrameCompassPart::AxisZ)
    {
        axisIndex = 2;
    }
    else if (part != RobotBodyFrameCompassPart::AxisX)
    {
        return false;
    }

    compassDragMode_ = CompassDragMode::TranslateAxis;
    compassAxisWorld_ = matrixAxisWorld(compassStartMatrix_, axisIndex);
    compassCaptureActive_ = true;
    return true;
}

bool RobotOsgModelSelectionManager::handleCompassMousePress(
    int x,
    int y,
    int widgetWidth,
    int widgetHeight)
{
    (void)widgetWidth;

    if (!interactionEnabled_ || !selectedModel_)
    {
        // 未选中时不显示罗盘，也不响应罗盘拖拽
        return false;
    }

    const PickHit hit = pickAt(x, y, widgetHeight);
    if (hit.compassPart == RobotBodyFrameCompassPart::None || !hit.modelData)
    {
        return false;
    }

    // 只允许拖拽当前选中模型的罗盘
    if (hit.modelData != selectedModel_.get())
    {
        return false;
    }

    osg::MatrixTransform* transform = hit.modelData->transformNode();
    if (!transform)
    {
        return false;
    }

    selectModel(hit.modelData, transform);
    return beginCompassDrag(hit.compassPart, x, y, widgetHeight);
}

bool RobotOsgModelSelectionManager::handleCompassMouseDrag(
    int x,
    int y,
    int widgetWidth,
    int widgetHeight)
{
    (void)widgetWidth;

    if (!compassCaptureActive_ || !selectedTransform_ || !selectedModel_ || !viewer_)
    {
        return false;
    }

    osg::Camera* camera = viewer_->getCamera();
    if (!camera)
    {
        return false;
    }

    const float windowX = static_cast<float>(x);
    const float windowY = windowYFromQt(widgetHeight, y);

    if (compassDragMode_ == CompassDragMode::TranslateAxis)
    {
        double deltaAlongAxis = 0.0;
        if (!computeScreenAxisDragDelta(
                camera,
                compassOriginWorld_,
                compassAxisWorld_,
                compassStartWindowX_,
                compassStartWindowY_,
                windowX,
                windowY,
                widgetHeight,
                deltaAlongAxis))
        {
            return false;
        }

        osg::Matrixd newMatrix = compassStartMatrix_;
        newMatrix.setTrans(compassStartPosition_ + compassAxisWorld_ * deltaAlongAxis);
        applyCompassMatrix(newMatrix);
        return true;
    }

    if (compassDragMode_ == CompassDragMode::RotateAxis)
    {
        double angle = 0.0;
        bool haveAngle = false;

        if (!compassRotateUseScreenAngle_)
        {
            RobotOsgWorldRay ray;
            osg::Vec3d currentHit;
            if (computeWindowRay(camera, windowX, windowY, ray) &&
                intersectRayPlane(ray, compassOriginWorld_, compassAxisWorld_, currentHit))
            {
                osg::Vec3d startRadial = compassStartPlaneHit_ - compassOriginWorld_;
                startRadial = startRadial - compassAxisWorld_ * (startRadial * compassAxisWorld_);
                osg::Vec3d currentRadial = currentHit - compassOriginWorld_;
                currentRadial = currentRadial - compassAxisWorld_ * (currentRadial * compassAxisWorld_);
                if (startRadial.length2() >= 1e-8 && currentRadial.length2() >= 1e-8)
                {
                    startRadial.normalize();
                    currentRadial.normalize();
                    const double sinAngle = (startRadial ^ currentRadial) * compassAxisWorld_;
                    const double cosAngle = startRadial * currentRadial;
                    angle = std::atan2(sinAngle, cosAngle);
                    haveAngle = true;
                }
            }
        }

        if (!haveAngle)
        {
            angle = static_cast<double>(windowX - compassStartWindowX_) * kRotateRadiansPerPixel;
        }

        osg::Vec3d localAxis(0.0, 0.0, 0.0);
        if (compassRotateAxisIndex_ >= 0 && compassRotateAxisIndex_ <= 2)
        {
            localAxis[compassRotateAxisIndex_] = 1.0;
        }
        else
        {
            localAxis.z() = 1.0;
        }

        // OSG 行向量约定：局部（罗盘自身）轴旋转为 M' = R_local * R0 * T
        // （T*R0*R_local 会变成绕世界轴转，且弄乱平移）
        const osg::Matrixd newMatrix =
            osg::Matrixd::rotate(angle, localAxis) *
            compassStartRotation_ *
            osg::Matrixd::translate(compassStartPosition_);
        applyCompassMatrix(newMatrix);
        return true;
    }

    return false;
}

bool RobotOsgModelSelectionManager::handleCompassMouseRelease(
    int x,
    int y,
    int widgetWidth,
    int widgetHeight)
{
    (void)x;
    (void)y;
    (void)widgetWidth;
    (void)widgetHeight;

    const bool handled = compassCaptureActive_;
    if (handled && selectedModel_)
    {
        // 仅同步 UI/后端缓存，绝不 applyTransformMatrix（欧拉往返会瞬移）。
        selectedModel_->syncFromMatrix();
    }

    compassCaptureActive_ = false;
    compassDragMode_ = CompassDragMode::None;
    compassRotateUseScreenAngle_ = false;
    return handled;
}
