#include "ui/RobotOsgGlCanvas.h"
#include "app/RobotAppSettings.h"
#include "data/RobotDataManager.h"
#include "device/RobotArmDevice.h"
#include "device/RobotDeviceRegistry.h"
#include "io/RobotAppLogger.h"
#include "ui/osg/RobotOsgEeDragController.h"
#include "ui/RobotAppTheme.h"
#include "ui/RobotOsgMeshBuilder.h"
#include "ui/osg/RobotOsgBodyFrameCompassFactory.h"
#include "ui/osg/RobotOsgWorldFloorGridFactory.h"
#include "ui/osg/RobotOsgSceneModelFactory.h"
#include "io/RobotPlyPointCloudLoader.h"

#include "part/RobotOcctPartDocumentStore.h"
#include "io/RobotOcctModelExporter.h"
#include "io/RobotOcctModelImporter.h"
#include "part/RobotOcctFeatures.h"
#include "solid/RobotOcctSolidStore.h"
#include "workspace/RobotOcctWorkspace.h"
#include "ui/osg/RobotOsgModelRenderManager.h"
#include "ui/osg/RobotOsgArticulatedArmBuilder.h"
#include "ui/osg/RobotOsgSceneModelData.h"
#include "core/RobotTransform3d.h"

#include <osg/ComputeBoundsVisitor>
#include <osg/MatrixTransform>
#include <osg/Node>
#include "ui/osg/RobotOsgSceneUnits.h"
#include "ui/osg/RobotOsgTrackballManipulator.h"
#include "ui/osg/RobotOsgWorldAxesFactory.h"
#include "ui/osg/RobotOsgModelEditController.h"
#include "ui/osg/RobotOsgSolidModelingController.h"
#include "ui/osg/RobotOsgModelSurfacePicker.h"
#include "ui/osg/RobotOsgVisualHoleManager.h"

#include <QFileInfo>
#include <QHideEvent>
#include <QMetaType>
#include <QUuid>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QOpenGLContext>
#include <QShowEvent>
#include <QWheelEvent>

#include <algorithm>
#include <array>
#include <cmath>

#include <osg/ComputeBoundsVisitor>
#include <osg/Geode>
#include <osg/Geometry>
#include <osg/Group>
#include <osg/Light>
#include <osg/LightSource>
#include <osg/LineWidth>
#include <osg/Material>
#include <osg/Matrix>
#include <osg/Point>
#include <osg/ShapeDrawable>
#include <osg/Array>
#include <osg/Vec3d>
#include <osg/Vec4>
#include <osg/ComputeBoundsVisitor>
#include <osgDB/ReadFile>

#include <gp_Ax3.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>
#include <osgGA/GUIEventAdapter>
#include <osgViewer/GraphicsWindow>
#include <osgViewer/Viewer>

namespace
{
    using namespace RobotOsgSceneUnits;

    bool geometryUsesPoints(const osg::Geometry* geometry)
    {
        if (!geometry)
        {
            return false;
        }

        for (unsigned int index = 0; index < geometry->getNumPrimitiveSets(); ++index)
        {
            const osg::PrimitiveSet* primitiveSet = geometry->getPrimitiveSet(index);
            if (primitiveSet && primitiveSet->getMode() == GL_POINTS)
            {
                return true;
            }
        }

        return false;
    }

    float pointSizeForBounds(const osg::BoundingBox& bounds)
    {
        if (!bounds.valid())
        {
            return 2.0f;
        }

        const float extent = std::max({
            bounds.xMax() - bounds.xMin(),
            bounds.yMax() - bounds.yMin(),
            bounds.zMax() - bounds.zMin()});

        if (extent < 20.0f)
        {
            return 10.0f;
        }
        if (extent < 200.0f)
        {
            return 5.0f;
        }
        if (extent > 5000.0f)
        {
            return 3.0f;
        }

        return 2.0f;
    }
}

RobotOsgGlCanvas::RobotOsgGlCanvas(QWidget* parent)
    : QOpenGLWidget(parent)
{
    qRegisterMetaType<RobotOsgModelInfo>("RobotOsgModelInfo");

    setContextMenuPolicy(Qt::NoContextMenu);
    setFocusPolicy(Qt::StrongFocus);
    setMouseTracking(true);
    setUpdateBehavior(QOpenGLWidget::NoPartialUpdate);
    setMinimumSize(400, 300);

    root_ = new osg::Group;
    axesRoot_ = createWorldAxes(kWorldAxisLengthMm);
    worldFloorGridParams_ = RobotWorldFloorGridParams{};
    worldFloorGridParams_.normalize();
    floorRoot_ = createWorldFloorGrid(worldFloorGridParams_);
    contentRoot_ = new osg::Group;
    compassOverlayRoot_ = new osg::Group;
    compassOverlayRoot_->setName("RobotCompassOverlayRoot");
    eeTrajectoryRoot_ = new osg::Group;
    eeTrajectoryRoot_->setName("RobotEeTrajectoryRoot");
    root_->addChild(floorRoot_);
    root_->addChild(axesRoot_);
    root_->addChild(contentRoot_);
    root_->addChild(eeTrajectoryRoot_);
    polishingPathRoot_ = new osg::Group;
    polishingPathRoot_->setName("RobotPolishingPathRoot");
    root_->addChild(polishingPathRoot_);
    root_->addChild(compassOverlayRoot_);
    setupSceneLighting();
    applySceneLightingState();

    viewer_ = new osgViewer::Viewer;
    viewer_->setThreadingModel(osgViewer::Viewer::SingleThreaded);
    viewer_->setSceneData(root_);
    viewer_->setCameraManipulator(new RobotOsgTrackballManipulator);
    selectionManager_.setViewer(viewer_.get());
    selectionManager_.setContentRoot(contentRoot_.get());
    // 机械臂不挂本体罗盘：改用末端执行器罗盘做 IK 拖动。
    selectionManager_.setCompassAttachParentResolver(
        [this](RobotOsgSceneModelData* modelData, osg::MatrixTransform* wrapper) -> osg::Group* {
            if (!modelData)
            {
                return wrapper;
            }

            const QString modelId = QString::fromStdString(modelData->id());
            if (articulatedArms_.contains(modelId))
            {
                return nullptr;
            }

            return wrapper;
        });
    eeDragController_.setViewer(viewer_.get());
    eeDragController_.setOverlayRoot(compassOverlayRoot_.get());
    eeDragController_.setArmSceneLookup(
        [this](const QString& armId, RobotOsgEeDragController::ArmSceneFrame& outFrame) {
            if (!articulatedArms_.contains(armId))
            {
                return false;
            }
            const RobotOsgArticulatedArmHandles& handles = articulatedArms_.value(armId);
            outFrame.wrapper = findArmWrapperTransform(armId);
            outFrame.displayRoot = handles.displayRoot;
            outFrame.eeLink = handles.linkTransforms.empty()
                ? nullptr
                : handles.linkTransforms.back();
            return outFrame.wrapper != nullptr && outFrame.displayRoot != nullptr;
        });
    eeDragController_.setArmDeviceLookup(
        [this](const QString& armId) {
            return deviceRegistry_ ? deviceRegistry_->armDevice(armId) : nullptr;
        });
    eeDragController_.setJointsAppliedHandler(
        [this](const std::shared_ptr<RobotArmDevice>& arm, bool commitUi) {
            updateArticulatedArm(arm);
            if (commitUi)
            {
                Q_EMIT armJointsEdited(arm);
            }
        });
    modelRenderManager_.setContentRoot(contentRoot_.get());

    modelEditController_ = new RobotOsgModelEditController(this);
    modelEditController_->setViewer(viewer_.get(), contentRoot_.get(), compassOverlayRoot_.get());
    modelEditController_->setCutCompleteHandler(
        [this](const QString& modelId, const RobotOcctMeshData& mesh) {
            replaceModelMesh(modelId, mesh);
        });
    modelEditController_->setVisualHoleHandler(
        [this](const QString& modelId, const RobotOsgModelSurfaceHit& hit, double radius, double depth) {
            if (!hit.wrapper)
            {
                return false;
            }

            RobotOsgVisualHoleRecord record;
            record.localPoint = hit.shapePoint;
            record.localAxis = hit.shapeNormal;
            const double axisLength = record.localAxis.length();
            if (axisLength > 1.0e-12)
            {
                record.localAxis /= axisLength;
            }
            record.radius = radius;
            record.depth = depth;
            const bool added = visualHoleManager_.addHole(modelId, hit.wrapper, record);
            if (added)
            {
                update();
            }
            return added;
        });
    sketchOverlayRoot_ = new osg::Group;
    sketchOverlayRoot_->setName("RobotSketchOverlayRoot");
    root_->addChild(sketchOverlayRoot_.get());

    solidModelingController_ = new RobotOsgSolidModelingController(this);
    solidModelingController_->setViewer(viewer_.get(), contentRoot_.get(), sketchOverlayRoot_.get());
    connect(solidModelingController_, &RobotOsgSolidModelingController::statusMessage, this, &RobotOsgGlCanvas::solidModelingStatus);
    connect(solidModelingController_, &RobotOsgSolidModelingController::facePlanePicked, this,
        [this](const gp_Pnt& point, const gp_Vec& normal) {
            Q_EMIT solidModelingFacePlanePicked(
                point.X(), point.Y(), point.Z(),
                normal.X(), normal.Y(), normal.Z());
        });
    connect(solidModelingController_, &RobotOsgSolidModelingController::threePointPlanePicked, this,
        [this](const gp_Pnt& p1, const gp_Pnt& p2, const gp_Pnt& p3) {
            Q_EMIT solidModelingThreePointPlanePicked(
                p1.X(), p1.Y(), p1.Z(),
                p2.X(), p2.Y(), p2.Z(),
                p3.X(), p3.Y(), p3.Z());
        });
    connect(solidModelingController_, &RobotOsgSolidModelingController::edgeIndexPicked, this, &RobotOsgGlCanvas::solidModelingEdgeIndexPicked);
    connect(solidModelingController_, &RobotOsgSolidModelingController::viewportSketchEntityAdded, this, [this]() {
        Q_EMIT solidModelingViewportSketchChanged();
        update();
    });

    connect(modelEditController_, &RobotOsgModelEditController::statusMessage, this, &RobotOsgGlCanvas::modelOperationStatus);
    connect(modelEditController_, &RobotOsgModelEditController::cutBusyChanged, this, &RobotOsgGlCanvas::modelOperationBusyChanged);
}

RobotOsgGlCanvas::~RobotOsgGlCanvas() = default;

void RobotOsgGlCanvas::setDataManager(RobotDataManager* manager)
{
    dataManager_ = manager;
    selectionManager_.setModelTransformSyncHandler(
        [this](RobotOsgSceneModelData* modelData) {
            if (!dataManager_ || !modelData)
            {
                return;
            }

            const RobotOsgModelInfo info = modelData->toModelInfo();
            Pose6d pose;
            pose.x = info.positionX;
            pose.y = info.positionY;
            pose.z = info.positionZ;
            pose.rx = info.rotationX;
            pose.ry = info.rotationY;
            pose.rz = info.rotationZ;
            dataManager_->syncSceneModelPose(info.id, pose);
        });
}

void RobotOsgGlCanvas::setOcctWorkspace(RobotOcctWorkspace* workspace)
{
    occtWorkspace_ = workspace;
    RobotOcctSolidStore* solidStore = workspace ? &workspace->solidStore() : nullptr;
    if (modelEditController_)
    {
        modelEditController_->setSolidStore(solidStore);
    }
    if (solidModelingController_)
    {
        solidModelingController_->setSolidStore(solidStore);
    }
}

void RobotOsgGlCanvas::setDeviceRegistry(RobotDeviceRegistry* registry)
{
    deviceRegistry_ = registry;
    eeDragController_.setArmDeviceLookup(
        [this](const QString& armId) {
            return deviceRegistry_ ? deviceRegistry_->armDevice(armId) : nullptr;
        });
}

namespace
{
    /// 与 RobotOsgArticulatedArmBuilder::toOsgMatrix 互逆，再按场景 mm→m 还原 Pose6d。
    Pose6d poseFromOsgMatrixSceneMm(const osg::Matrixd& osgMatrix)
    {
        std::array<double, 16> matrix{};
        for (int row = 0; row < 3; ++row)
        {
            for (int col = 0; col < 3; ++col)
            {
                matrix[row * 4 + col] = osgMatrix(col, row);
            }
            matrix[row * 4 + 3] = RobotOsgSceneUnits::sceneToMeters(osgMatrix(3, row));
        }
        matrix[15] = 1.0;
        return RobotTransform3d(matrix).toPose();
    }
}

void RobotOsgGlCanvas::syncSelectedModelToBackend()
{
    RobotOsgSceneModelData* modelData = selectionManager_.selectedModel();
    if (!modelData)
    {
        return;
    }

    const RobotOsgModelInfo info = modelData->toModelInfo();
    if (info.kind == RobotOsgModelKind::PoseWaypoint)
    {
        syncPoseWaypointTransformIfNeeded(info);
        return;
    }

    if (!dataManager_)
    {
        return;
    }

    Pose6d pose;
    pose.x = info.positionX;
    pose.y = info.positionY;
    pose.z = info.positionZ;
    pose.rx = info.rotationX;
    pose.ry = info.rotationY;
    pose.rz = info.rotationZ;
    dataManager_->syncSceneModelPose(info.id, pose);
}

bool RobotOsgGlCanvas::tryWaypointPoseInArmBase(
    const QString& waypointId,
    const QString& armId,
    Pose6d& outPoseMeters) const
{
    if (!contentRoot_ || waypointId.isEmpty())
    {
        return false;
    }

    osg::MatrixTransform* waypointWrapper = nullptr;
    for (unsigned int index = 0; index < contentRoot_->getNumChildren(); ++index)
    {
        auto* wrapper = dynamic_cast<osg::MatrixTransform*>(contentRoot_->getChild(index));
        if (!wrapper)
        {
            continue;
        }
        RobotOsgSceneModelData* modelData = RobotOsgSceneModelData::fromNode(wrapper);
        if (modelData && modelData->toModelInfo().id == waypointId)
        {
            waypointWrapper = wrapper;
            break;
        }
    }
    if (!waypointWrapper)
    {
        return false;
    }

    osg::Matrixd waypointSceneMm = waypointWrapper->getMatrix();
    if (!armId.isEmpty() && articulatedArms_.contains(armId))
    {
        osg::Matrixd armWrapperMm;
        for (unsigned int index = 0; index < contentRoot_->getNumChildren(); ++index)
        {
            auto* wrapper = dynamic_cast<osg::MatrixTransform*>(contentRoot_->getChild(index));
            if (!wrapper)
            {
                continue;
            }
            RobotOsgSceneModelData* modelData = RobotOsgSceneModelData::fromNode(wrapper);
            if (modelData && modelData->toModelInfo().id == armId)
            {
                armWrapperMm = wrapper->getMatrix();
                break;
            }
        }
        const RobotOsgArticulatedArmHandles& handles = articulatedArms_.value(armId);
        osg::Matrixd armBaseMm;
        if (handles.displayRoot)
        {
            const osg::MatrixList worldMats = handles.displayRoot->getWorldMatrices();
            armBaseMm = !worldMats.empty() ? worldMats.front() : handles.displayRoot->getMatrix();
        }
        else
        {
            armBaseMm = armWrapperMm;
        }
        // OSG：scene = local * base → local = scene * inv(base)
        waypointSceneMm = waypointSceneMm * osg::Matrixd::inverse(armBaseMm);
    }

    outPoseMeters = poseFromOsgMatrixSceneMm(waypointSceneMm);
    return true;
}

void RobotOsgGlCanvas::syncPoseWaypointTransformIfNeeded(const RobotOsgModelInfo& info)
{
    if (info.kind != RobotOsgModelKind::PoseWaypoint || info.id.isEmpty())
    {
        return;
    }

    const QString armId = waypointArmIds_.value(info.id);
    Pose6d poseMeters;
    if (!tryWaypointPoseInArmBase(info.id, armId, poseMeters))
    {
        return;
    }

    // 同步轨迹点数据对象上的位姿元数据（若存在）。
    if (dataManager_)
    {
        RobotDataObject object = dataManager_->objectById(info.id);
        if (object.isValid() && object.kind == RobotDataKind::TrajectoryPoint)
        {
            object.metadata.insert(QStringLiteral("X_m"), poseMeters.x);
            object.metadata.insert(QStringLiteral("Y_m"), poseMeters.y);
            object.metadata.insert(QStringLiteral("Z_m"), poseMeters.z);
            object.metadata.insert(QStringLiteral("Rx_deg"), poseMeters.rx);
            object.metadata.insert(QStringLiteral("Ry_deg"), poseMeters.ry);
            object.metadata.insert(QStringLiteral("Rz_deg"), poseMeters.rz);
            dataManager_->upsertObject(object);
        }
    }

    Q_EMIT poseWaypointTransformed(info.id, poseMeters, armId);
}

void RobotOsgGlCanvas::setActive(bool active)
{
    active_ = active;
    setUpdatesEnabled(active);
    if (active)
    {
        show();
        update();
    }
    else
    {
        stopRotateDrag();
        if (context() && context()->isValid())
        {
            makeCurrent();
            doneCurrent();
        }
        hide();
    }
}

void RobotOsgGlCanvas::showEvent(QShowEvent* event)
{
    QOpenGLWidget::showEvent(event);
    active_ = true;
    setUpdatesEnabled(true);
}

void RobotOsgGlCanvas::hideEvent(QHideEvent* event)
{
    stopRotateDrag();
    setUpdatesEnabled(false);
    active_ = false;
    if (context() && context()->isValid())
    {
        makeCurrent();
        doneCurrent();
    }
    QOpenGLWidget::hideEvent(event);
}

void RobotOsgGlCanvas::setupSceneLighting()
{
    osg::ref_ptr<osg::Light> light = new osg::Light;
    light->setLightNum(0);
    // 头灯：在相机坐标系中从观察者方向照向场景（w=0 表示方向光）。
    light->setPosition(osg::Vec4(0.0f, 0.0f, 1.0f, 0.0f));
    light->setAmbient(osg::Vec4(0.35f, 0.35f, 0.38f, 1.0f));
    light->setDiffuse(osg::Vec4(0.85f, 0.85f, 0.88f, 1.0f));
    light->setSpecular(osg::Vec4(0.6f, 0.6f, 0.6f, 1.0f));

    osg::ref_ptr<osg::LightSource> lightSource = new osg::LightSource;
    lightSource->setLight(light);
    lightSource->setReferenceFrame(osg::LightSource::RELATIVE_RF);
    lightSource->setLocalStateSetModes(osg::StateAttribute::ON);
    sceneLightSource_ = lightSource;
}

void RobotOsgGlCanvas::applySceneLightingState()
{
    const bool enabled = RobotAppSettings::instance().sceneLightingEnabled();

    if (sceneLightSource_.valid())
    {
        sceneLightSource_->setNodeMask(enabled ? ~0u : 0u);
    }

    if (!contentRoot_)
    {
        update();
        return;
    }

    struct LightingVisitor : public osg::NodeVisitor
    {
        explicit LightingVisitor(bool lightingEnabled)
            : osg::NodeVisitor(osg::NodeVisitor::TRAVERSE_ALL_CHILDREN)
            , lightingEnabled_(lightingEnabled)
        {
        }

        void apply(osg::Geode& geode) override
        {
            if (geode.getName() == "RobotSceneModelPickProxy")
            {
                return;
            }

            for (unsigned int index = 0; index < geode.getNumDrawables(); ++index)
            {
                osg::Drawable* drawable = geode.getDrawable(index);
                if (!drawable)
                {
                    continue;
                }

                osg::Geometry* geometry = drawable->asGeometry();
                if (geometry)
                {
                    osg::StateSet* stateSet = geometry->getOrCreateStateSet();
                    if (geometryUsesPoints(geometry))
                    {
                        stateSet->setMode(
                            GL_LIGHTING,
                            osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
                        continue;
                    }

                    stateSet->setMode(
                        GL_LIGHTING,
                        lightingEnabled_ ? osg::StateAttribute::ON : osg::StateAttribute::OFF);
                    continue;
                }

                if (dynamic_cast<osg::ShapeDrawable*>(drawable))
                {
                    osg::StateSet* stateSet = drawable->getOrCreateStateSet();
                    stateSet->setMode(
                        GL_LIGHTING,
                        lightingEnabled_ ? osg::StateAttribute::ON : osg::StateAttribute::OFF);
                }
            }
        }

        bool lightingEnabled_ = true;
    };

    LightingVisitor visitor(enabled);
    contentRoot_->accept(visitor);
    update();
}

void RobotOsgGlCanvas::setSceneLightingEnabled(bool enabled)
{
    RobotAppSettings::instance().setSceneLightingEnabled(enabled);
    applySceneLightingState();
}

void RobotOsgGlCanvas::setupViewer()
{
    if (viewerReady_)
    {
        return;
    }

    osg::ref_ptr<osg::GraphicsContext::Traits> traits = new osg::GraphicsContext::Traits;
    traits->x = 0;
    traits->y = 0;
    traits->width = std::max(width(), 1);
    traits->height = std::max(height(), 1);
    traits->windowDecoration = false;
    traits->doubleBuffer = true;
    traits->sharedContext = nullptr;

    osg::ref_ptr<osgViewer::GraphicsWindowEmbedded> graphicsWindow =
        new osgViewer::GraphicsWindowEmbedded(traits);

    viewer_->getCamera()->setGraphicsContext(graphicsWindow);
    viewer_->getCamera()->setViewport(new osg::Viewport(0, 0, traits->width, traits->height));
    const QColor clearColor = RobotAppTheme::colorsFor(RobotAppTheme::currentTheme()).viewerBackground;
    viewer_->getCamera()->setClearColor(osg::Vec4(
        clearColor.redF(),
        clearColor.greenF(),
        clearColor.blueF(),
        1.0f));
    viewer_->getCamera()->setProjectionMatrixAsPerspective(
        45.0,
        static_cast<double>(traits->width) / static_cast<double>(traits->height),
        0.01,
        100000.0);

    if (sceneLightSource_.valid())
    {
        viewer_->getCamera()->addChild(sceneLightSource_);
    }

    viewer_->realize();
    viewerReady_ = true;

    // 软件默认视角：等轴测（前右上）
    setStandardView(StandardView::IsoFrontRight);
}

void RobotOsgGlCanvas::initializeGL()
{
    setupViewer();
}

void RobotOsgGlCanvas::resizeGL(int w, int h)
{
    if (!viewerReady_)
    {
        return;
    }

    viewer_->getCamera()->setViewport(new osg::Viewport(0, 0, w, h));
    if (h > 0)
    {
        viewer_->getCamera()->setProjectionMatrixAsPerspective(
            45.0,
            static_cast<double>(w) / static_cast<double>(h),
            0.01,
            100000.0);
    }
}

void RobotOsgGlCanvas::paintGL()
{
    if (!viewerReady_ || !active_)
    {
        return;
    }

    viewer_->frame();
}

void RobotOsgGlCanvas::configurePointCloudRendering(osg::Node* node)
{
    struct PointCloudVisitor : public osg::NodeVisitor
    {
        PointCloudVisitor()
            : osg::NodeVisitor(osg::NodeVisitor::TRAVERSE_ALL_CHILDREN)
        {
        }

        void apply(osg::Geode& geode) override
        {
            geode.setName("RobotPointCloudGeode");
            for (unsigned int i = 0; i < geode.getNumDrawables(); ++i)
            {
                osg::Geometry* geometry = geode.getDrawable(i)->asGeometry();
                if (!geometry)
                {
                    continue;
                }

                geometry->setUseDisplayList(false);
                geometry->setUseVertexBufferObjects(true);

                osg::ComputeBoundsVisitor boundsVisitor;
                geometry->accept(boundsVisitor);
                const float pointSize = pointSizeForBounds(boundsVisitor.getBoundingBox());

                osg::StateSet* stateSet = geometry->getOrCreateStateSet();
                stateSet->setMode(
                    GL_LIGHTING,
                    osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
                stateSet->setAttribute(new osg::Point(pointSize), osg::StateAttribute::ON);
            }
        }
    };

    PointCloudVisitor visitor;
    node->accept(visitor);
}

osg::Vec3d RobotOsgGlCanvas::contentCenter() const
{
    if (!contentRoot_ || contentRoot_->getNumChildren() == 0)
    {
        return osg::Vec3d(0.0, 0.0, 0.0);
    }

    osg::ComputeBoundsVisitor visitor;
    contentRoot_->accept(visitor);
    const osg::BoundingBox& box = visitor.getBoundingBox();
    if (!box.valid())
    {
        return osg::Vec3d(0.0, 0.0, 0.0);
    }

    return box.center();
}

double RobotOsgGlCanvas::contentRadius() const
{
    if (!contentRoot_ || contentRoot_->getNumChildren() == 0)
    {
        return kDefaultViewDistanceMm;
    }

    osg::ComputeBoundsVisitor visitor;
    contentRoot_->accept(visitor);
    const osg::BoundingBox& box = visitor.getBoundingBox();
    if (!box.valid())
    {
        return kDefaultViewDistanceMm;
    }

    const double dx = box.xMax() - box.xMin();
    const double dy = box.yMax() - box.yMin();
    const double dz = box.zMax() - box.zMin();
    return std::max({dx, dy, dz, kMinViewDistanceMm}) * 0.55;
}

void RobotOsgGlCanvas::frameToNode(osg::Node* node)
{
    if (!node || !viewer_->getCameraManipulator())
    {
        return;
    }

    osg::Vec3d center;
    double radius = 0.0;

    osg::ComputeBoundsVisitor boundsVisitor;
    node->accept(boundsVisitor);
    const osg::BoundingBox& box = boundsVisitor.getBoundingBox();
    if (box.valid())
    {
        center = box.center();
        const double dx = box.xMax() - box.xMin();
        const double dy = box.yMax() - box.yMin();
        const double dz = box.zMax() - box.zMin();
        radius = std::max({dx, dy, dz, 1.0e-4}) * 0.65;
    }
    else
    {
        const osg::BoundingSphere& bounds = node->getBound();
        if (!bounds.valid())
        {
            return;
        }
        center = bounds.center();
        radius = bounds.radius() * 0.65;
    }

    radius = std::max(radius, kMinViewDistanceMm);

    auto* manipulator = dynamic_cast<osgGA::TrackballManipulator*>(viewer_->getCameraManipulator());
    if (!manipulator)
    {
        return;
    }

    // 默认等轴测（前右上）：eye = center + (d, -d, d)
    const double distance = std::max(radius * 2.8, kMinViewDistanceMm * 2.0);
    const osg::Vec3d eye = center + osg::Vec3d(distance, -distance, distance);
    manipulator->setHomePosition(eye, center, osg::Vec3d(0.0, 0.0, 1.0));
    manipulator->home(0.0);
}

void RobotOsgGlCanvas::setStandardView(StandardView view)
{
    auto* manipulator = dynamic_cast<osgGA::TrackballManipulator*>(viewer_->getCameraManipulator());
    if (!manipulator)
    {
        return;
    }

    const osg::Vec3d center = contentCenter();
    const double radius = contentRadius();
    const double distance = std::max(radius * 2.8, kMinViewDistanceMm * 2.0);

    osg::Vec3d eye = center;
    osg::Vec3d up(0.0, 0.0, 1.0);

    switch (view)
    {
    case StandardView::Front:
        eye += osg::Vec3d(0.0, -distance, 0.0);
        break;
    case StandardView::Back:
        eye += osg::Vec3d(0.0, distance, 0.0);
        break;
    case StandardView::Left:
        eye += osg::Vec3d(-distance, 0.0, 0.0);
        break;
    case StandardView::Right:
        eye += osg::Vec3d(distance, 0.0, 0.0);
        break;
    case StandardView::Top:
        eye += osg::Vec3d(0.0, 0.0, distance);
        up.set(0.0, 1.0, 0.0);
        break;
    case StandardView::Bottom:
        eye += osg::Vec3d(0.0, 0.0, -distance);
        up.set(0.0, -1.0, 0.0);
        break;
    case StandardView::IsoFrontRight:
        eye += osg::Vec3d(distance, -distance, distance);
        break;
    case StandardView::IsoBackLeft:
        eye += osg::Vec3d(-distance, distance, distance);
        break;
    }

    manipulator->setHomePosition(eye, center, up);
    manipulator->home(0.0);
    update();
}

void RobotOsgGlCanvas::zoomView(double factor)
{
    if (factor <= 0.0)
    {
        return;
    }

    auto* manipulator = dynamic_cast<osgGA::TrackballManipulator*>(viewer_->getCameraManipulator());
    if (!manipulator)
    {
        return;
    }

    const double distance = manipulator->getDistance();
    manipulator->setDistance(std::max(distance / factor, kMinViewDistanceMm * 0.2));
    update();
}

void RobotOsgGlCanvas::frameContent()
{
    if (!contentRoot_ || contentRoot_->getNumChildren() == 0)
    {
        setStandardView(StandardView::IsoFrontRight);
        return;
    }

    frameToNode(contentRoot_.get());
    update();
}

void RobotOsgGlCanvas::setViewerBackgroundColor(const QColor& color)
{
    if (!viewer_ || !viewer_->getCamera())
    {
        return;
    }

    viewer_->getCamera()->setClearColor(osg::Vec4(
        color.redF(),
        color.greenF(),
        color.blueF(),
        1.0f));
    update();
}

bool RobotOsgGlCanvas::displayModel(osg::Node* node, const RobotOsgModelLoadOptions& options)
{
    if (!node || !contentRoot_)
    {
        return false;
    }

    RobotOsgModelLoadOptions resolvedOptions = options;
    const bool hadScene = hasScene();
    const bool isPointCloud = resolvedOptions.kind == RobotOsgModelKind::PointCloud;
    // 点云坐标本身即世界/相机系，禁止再按包围盒排队偏移，否则 YOLO 与特征层会错位。
    if (!isPointCloud && !resolvedOptions.hasInitialPosition && hadScene)
    {
        const osg::Vec3d nextPosition = nextModelPosition(node);
        resolvedOptions.hasInitialPosition = true;
        resolvedOptions.initialPositionX = nextPosition.x();
        resolvedOptions.initialPositionY = nextPosition.y();
        resolvedOptions.initialPositionZ = nextPosition.z();
    }

    osg::ref_ptr<osg::MatrixTransform> modelRoot = wrapSceneModelNode(node, resolvedOptions);
    if (!modelRoot)
    {
        return false;
    }

    clearSelection();
    contentRoot_->addChild(modelRoot);
    scenePath_ = resolvedOptions.sourcePath;
    applySceneLightingState();
    if (!resolvedOptions.skipAutoFrame)
    {
        if (hadScene)
        {
            frameContent();
        }
        else
        {
            frameToNode(modelRoot.get());
        }
    }
    Q_EMIT sceneModelsChanged();
    update();
    return true;
}

bool RobotOsgGlCanvas::displayColoredPointCloud(
    const RobotColoredPointCloud& cloud,
    const RobotOsgModelLoadOptions& options)
{
    osg::ref_ptr<osg::Node> node = buildOsgNodeFromColoredPointCloud(cloud);
    if (!node)
    {
        return false;
    }

    RobotOsgModelLoadOptions resolvedOptions = options;
    resolvedOptions.kind = RobotOsgModelKind::PointCloud;
    // 点云顶点已是绝对坐标，不可再做内容居中。
    resolvedOptions.skipContentCentering = true;
    if (!resolvedOptions.hasInitialPosition)
    {
        resolvedOptions.hasInitialPosition = true;
        resolvedOptions.initialPositionX = 0.0;
        resolvedOptions.initialPositionY = 0.0;
        resolvedOptions.initialPositionZ = 0.0;
    }

    configurePointCloudRendering(node.get());
    if (!displayModel(node.get(), resolvedOptions))
    {
        return false;
    }

    if (!resolvedOptions.skipAutoFrame && contentRoot_ && contentRoot_->getNumChildren() > 0)
    {
        frameToNode(contentRoot_->getChild(contentRoot_->getNumChildren() - 1));
        update();
    }

    return true;
}

bool RobotOsgGlCanvas::displayArticulatedArm(const std::shared_ptr<RobotArmDevice>& arm)
{
    if (!arm || !contentRoot_ || arm->id().isEmpty())
    {
        RV_LOG_WARN(QStringLiteral("[ArmDiag] displayArticulatedArm 失败: arm/contentRoot/id 无效"));
        return false;
    }

    RV_LOG_INFO(QStringLiteral("[ArmDiag] ===== 视口显示机械臂 ====="));
    RV_LOG_INFO(QStringLiteral("[ArmDiag] name=%1 id=%2 urdfJoints=%3 sceneJoints=%4")
        .arg(arm->name(), arm->id())
        .arg(arm->urdfJoints().size())
        .arg(arm->urdfSceneJoints().size()));

    if (articulatedArms_.contains(arm->id()))
    {
        const RobotOsgArticulatedArmHandles& existing = articulatedArms_.value(arm->id());
        const size_t expectedJointCount = arm->usesUrdfKinematics()
            ? arm->urdfJoints().size()
            : arm->actuatedJointCount();
        RV_LOG_INFO(QStringLiteral("[ArmDiag] 已缓存 arm: linkTransforms=%1 期望=%2 usesUrdfTree=%3")
            .arg(existing.linkTransforms.size())
            .arg(expectedJointCount)
            .arg(existing.usesUrdfJointTree ? 1 : 0));
        if (existing.linkTransforms.size() == expectedJointCount)
        {
            RV_LOG_INFO(QStringLiteral("[ArmDiag] 走 update 路径(不重建场景)"));
            updateArticulatedArm(arm);
            return true;
        }

        RV_LOG_WARN(QStringLiteral("[ArmDiag] linkTransforms 数量不匹配, 强制移除并重建"));
        removeArticulatedArm(arm->id());
    }
    else
    {
        RV_LOG_INFO(QStringLiteral("[ArmDiag] 首次显示, 完整构建场景"));
    }

    const RobotOsgArticulatedArmHandles handles =
        RobotOsgArticulatedArmBuilder::build(*arm);
    if (!handles.displayRoot)
    {
        RV_LOG_ERROR(QStringLiteral("[ArmDiag] build 失败: displayRoot 为空"));
        return false;
    }

    RobotOsgModelLoadOptions options;
    options.modelId = arm->id();
    options.displayName = arm->name();
    options.sourcePath = arm->sourcePath();
    options.kind = RobotOsgModelKind::Unknown;
    options.skipContentCentering = true;

    osg::ref_ptr<osg::MatrixTransform> modelRoot =
        wrapSceneModelNode(handles.displayRoot.get(), options);
    if (!modelRoot)
    {
        RV_LOG_ERROR(QStringLiteral("[ArmDiag] wrapSceneModelNode 失败"));
        return false;
    }

    // 机械臂本体坐标系在 displayRoot（含 baseTransformInWorld）。
    // 罗盘仅在选中时挂到 displayRoot，见 SelectionManager 的 compass 父节点解析。
    detachBodyFrameCompass(modelRoot.get());
    detachBodyFrameCompass(handles.displayRoot.get());
    handles.displayRoot->setMatrix(
        RobotOsgArticulatedArmBuilder::toOsgMatrixSceneMm(arm->baseTransformInWorld()));

    articulatedArms_.insert(arm->id(), handles);
    contentRoot_->addChild(modelRoot);
    applySceneLightingState();
    modelRoot->dirtyBound();
    frameToNode(modelRoot.get());
    Q_EMIT sceneModelsChanged();
    update();

    RV_LOG_INFO(QStringLiteral("[ArmDiag] 已加入场景 linkTransforms=%1")
        .arg(handles.linkTransforms.size()));
    RV_LOG_INFO(QStringLiteral("[ArmDiag] ===== 视口显示结束 ====="));
    return true;
}

void RobotOsgGlCanvas::updateArticulatedArm(const std::shared_ptr<RobotArmDevice>& arm)
{
    if (!arm || arm->id().isEmpty())
    {
        return;
    }

    const QString armId = arm->id();
    if (!articulatedArms_.contains(armId))
    {
        return;
    }

    RobotOsgArticulatedArmBuilder::updateLinkTransforms(
        articulatedArms_.value(armId),
        *arm);
    if (eeDragController_.activeArmId() == armId)
    {
        eeDragController_.refreshPose();
    }
    if (eeTrajectoryRecording_)
    {
        appendEeTrajectorySample(arm);
    }
    update();
}

void RobotOsgGlCanvas::setEeTrajectoryRecording(bool enabled)
{
    eeTrajectoryRecording_ = enabled;
    if (enabled)
    {
        eeTrajectoryHasLast_ = false;
    }
}

void RobotOsgGlCanvas::clearEeTrajectory()
{
    eeTrajectoryHasLast_ = false;
    if (eeTrajectoryGeometry_)
    {
        if (auto* vertices = dynamic_cast<osg::Vec3Array*>(eeTrajectoryGeometry_->getVertexArray()))
        {
            vertices->clear();
            vertices->dirty();
        }
        eeTrajectoryGeometry_->removePrimitiveSet(0, eeTrajectoryGeometry_->getNumPrimitiveSets());
        eeTrajectoryGeometry_->dirtyDisplayList();
        eeTrajectoryGeometry_->dirtyBound();
    }
    update();
}

void RobotOsgGlCanvas::clearPolishingPathPreview()
{
    if (polishingPathRoot_)
    {
        polishingPathRoot_->removeChildren(0, polishingPathRoot_->getNumChildren());
    }
    update();
}

void RobotOsgGlCanvas::setPolishingPathPreview(const std::vector<Pose6d>& posesMeters)
{
    if (!polishingPathRoot_)
    {
        return;
    }
    polishingPathRoot_->removeChildren(0, polishingPathRoot_->getNumChildren());
    if (posesMeters.size() < 2)
    {
        update();
        return;
    }

    osg::ref_ptr<osg::Vec3Array> vertices = new osg::Vec3Array;
    vertices->reserve(static_cast<unsigned int>(posesMeters.size()));
    for (const Pose6d& pose : posesMeters)
    {
        vertices->push_back(osg::Vec3(
            static_cast<float>(RobotOsgSceneUnits::metersToScene(pose.x)),
            static_cast<float>(RobotOsgSceneUnits::metersToScene(pose.y)),
            static_cast<float>(RobotOsgSceneUnits::metersToScene(pose.z))));
    }

    osg::ref_ptr<osg::Geometry> geometry = new osg::Geometry;
    geometry->setVertexArray(vertices.get());
    osg::ref_ptr<osg::Vec4Array> colors = new osg::Vec4Array;
    colors->push_back(osg::Vec4(1.0f, 0.35f, 0.1f, 1.0f));
    geometry->setColorArray(colors.get(), osg::Array::BIND_OVERALL);
    geometry->addPrimitiveSet(new osg::DrawArrays(
        GL_LINE_STRIP,
        0,
        static_cast<GLsizei>(vertices->size())));

    osg::StateSet* stateSet = geometry->getOrCreateStateSet();
    stateSet->setMode(GL_LIGHTING, osg::StateAttribute::OFF);
    stateSet->setAttributeAndModes(new osg::LineWidth(3.0f), osg::StateAttribute::ON);
    stateSet->setMode(GL_DEPTH_TEST, osg::StateAttribute::OFF);
    stateSet->setRenderBinDetails(95, "RenderBin");

    osg::ref_ptr<osg::Geode> geode = new osg::Geode;
    geode->addDrawable(geometry.get());
    polishingPathRoot_->addChild(geode);
    update();
}

void RobotOsgGlCanvas::ensureEeTrajectoryDrawable()
{
    if (!eeTrajectoryRoot_)
    {
        return;
    }
    if (eeTrajectoryGeode_ && eeTrajectoryGeometry_)
    {
        return;
    }

    osg::ref_ptr<osg::Vec3Array> vertices = new osg::Vec3Array;
    eeTrajectoryGeometry_ = new osg::Geometry;
    eeTrajectoryGeometry_->setVertexArray(vertices.get());
    eeTrajectoryGeometry_->setUseDisplayList(false);
    eeTrajectoryGeometry_->setUseVertexBufferObjects(true);
    eeTrajectoryGeometry_->setDataVariance(osg::Object::DYNAMIC);

    osg::ref_ptr<osg::Vec4Array> colors = new osg::Vec4Array;
    colors->push_back(osg::Vec4(1.0f, 0.45f, 0.12f, 1.0f));
    eeTrajectoryGeometry_->setColorArray(colors.get(), osg::Array::BIND_OVERALL);

    osg::StateSet* stateSet = eeTrajectoryGeometry_->getOrCreateStateSet();
    stateSet->setMode(GL_LIGHTING, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
    stateSet->setMode(GL_BLEND, osg::StateAttribute::OFF);
    stateSet->setMode(GL_DEPTH_TEST, osg::StateAttribute::ON);
    stateSet->setAttributeAndModes(new osg::LineWidth(2.5f), osg::StateAttribute::ON);
    osg::ref_ptr<osg::Material> material = new osg::Material;
    material->setColorMode(osg::Material::OFF);
    material->setAmbient(osg::Material::FRONT_AND_BACK, osg::Vec4(1.0f, 0.45f, 0.12f, 1.0f));
    material->setDiffuse(osg::Material::FRONT_AND_BACK, osg::Vec4(1.0f, 0.45f, 0.12f, 1.0f));
    material->setEmission(osg::Material::FRONT_AND_BACK, osg::Vec4(0.35f, 0.12f, 0.02f, 1.0f));
    stateSet->setAttribute(material, osg::StateAttribute::ON | osg::StateAttribute::OVERRIDE);

    eeTrajectoryGeode_ = new osg::Geode;
    eeTrajectoryGeode_->addDrawable(eeTrajectoryGeometry_.get());
    eeTrajectoryRoot_->removeChildren(0, eeTrajectoryRoot_->getNumChildren());
    eeTrajectoryRoot_->addChild(eeTrajectoryGeode_);
}

void RobotOsgGlCanvas::appendEeTrajectorySample(const std::shared_ptr<RobotArmDevice>& arm)
{
    if (!arm || !contentRoot_ || !articulatedArms_.contains(arm->id()))
    {
        return;
    }

    ensureEeTrajectoryDrawable();
    if (!eeTrajectoryGeometry_)
    {
        return;
    }
    auto* vertices = dynamic_cast<osg::Vec3Array*>(eeTrajectoryGeometry_->getVertexArray());
    if (!vertices)
    {
        return;
    }

    const QString armId = arm->id();
    const RobotOsgArticulatedArmHandles& handles = articulatedArms_.value(armId);
    osg::Matrixd eeInSceneMm;
    if (!handles.linkTransforms.empty() && handles.linkTransforms.back())
    {
        const osg::MatrixList worldMats = handles.linkTransforms.back()->getWorldMatrices();
        eeInSceneMm = !worldMats.empty()
            ? worldMats.front()
            : handles.linkTransforms.back()->getMatrix();
    }
    else
    {
        osg::MatrixTransform* wrapper = findArmWrapperTransform(armId);
        const osg::Matrixd armWrapperMm = wrapper ? wrapper->getMatrix() : osg::Matrixd();
        const osg::Matrixd displayRootMm = handles.displayRoot
            ? handles.displayRoot->getMatrix()
            : osg::Matrixd();
        const osg::Matrixd eeInBaseMm =
            RobotOsgArticulatedArmBuilder::toOsgMatrixSceneMm(
                RobotTransform3d::fromPose(arm->endEffectorPose()));
        // OSG：world = eeLocal * display * wrapper
        eeInSceneMm = eeInBaseMm * displayRootMm * armWrapperMm;
    }
    const osg::Vec3d point = eeInSceneMm.getTrans();

    constexpr double kMinStepMm = 1.5;
    if (eeTrajectoryHasLast_)
    {
        const osg::Vec3d delta = point - eeTrajectoryLastPoint_;
        if (delta.length2() < kMinStepMm * kMinStepMm)
        {
            return;
        }
    }

    vertices->push_back(osg::Vec3(
        static_cast<float>(point.x()),
        static_cast<float>(point.y()),
        static_cast<float>(point.z())));
    vertices->dirty();
    eeTrajectoryLastPoint_ = point;
    eeTrajectoryHasLast_ = true;

    eeTrajectoryGeometry_->removePrimitiveSet(0, eeTrajectoryGeometry_->getNumPrimitiveSets());
    if (vertices->size() >= 2)
    {
        eeTrajectoryGeometry_->addPrimitiveSet(new osg::DrawArrays(
            GL_LINE_STRIP,
            0,
            static_cast<GLsizei>(vertices->size())));
    }
    eeTrajectoryGeometry_->dirtyBound();
}

bool RobotOsgGlCanvas::removeArticulatedArm(const QString& armId)
{
    if (armId.isEmpty())
    {
        return false;
    }

    if (eeDragController_.activeArmId() == armId)
    {
        eeDragController_.detach();
    }
    articulatedArms_.remove(armId);
    return removeModelById(armId);
}

bool RobotOsgGlCanvas::displayPoseWaypoint(
    const QString& id,
    const QString& name,
    const Pose6d& poseMeters,
    const QString& armId)
{
    if (id.isEmpty() || !contentRoot_)
    {
        return false;
    }

    removeModelById(id);

    constexpr float kWaypointAxisLengthMm = 40.0f;
    osg::ref_ptr<osg::Group> axes = createWorldAxes(kWaypointAxisLengthMm);
    if (!axes)
    {
        return false;
    }

    // 基座系末端位姿 → 场景 mm；若绑定机械臂则叠上臂的场景根与 baseTransform。
    const osg::Matrixd eeInBaseMm =
        RobotOsgArticulatedArmBuilder::toOsgMatrixSceneMm(RobotTransform3d::fromPose(poseMeters));
    osg::Matrixd waypointInSceneMm = eeInBaseMm;
    if (!armId.isEmpty() && articulatedArms_.contains(armId))
    {
        osg::Matrixd armWrapperMm;
        for (unsigned int index = 0; index < contentRoot_->getNumChildren(); ++index)
        {
            auto* wrapper = dynamic_cast<osg::MatrixTransform*>(contentRoot_->getChild(index));
            if (!wrapper)
            {
                continue;
            }
            RobotOsgSceneModelData* modelData = RobotOsgSceneModelData::fromNode(wrapper);
            if (modelData && modelData->toModelInfo().id == armId)
            {
                armWrapperMm = wrapper->getMatrix();
                break;
            }
        }
        const RobotOsgArticulatedArmHandles& handles = articulatedArms_.value(armId);
        osg::Matrixd armBaseMm;
        if (handles.displayRoot)
        {
            const osg::MatrixList worldMats = handles.displayRoot->getWorldMatrices();
            armBaseMm = !worldMats.empty() ? worldMats.front() : handles.displayRoot->getMatrix();
        }
        else
        {
            armBaseMm = armWrapperMm;
        }
        // OSG：scene = eeLocal * armBase
        waypointInSceneMm = eeInBaseMm * armBaseMm;
    }

    const osg::Vec3d translation = waypointInSceneMm.getTrans();
    osg::Matrixd rotationMatrix;
    waypointInSceneMm.getRotate().get(rotationMatrix);
    // 与 RobotOsgSceneModelData 一致的 ZYX 欧拉（度）
    const double r20 = rotationMatrix(2, 0);
    const double sy = std::sqrt(
        rotationMatrix(0, 0) * rotationMatrix(0, 0) + rotationMatrix(1, 0) * rotationMatrix(1, 0));
    double rxRad = 0.0;
    double ryRad = 0.0;
    double rzRad = 0.0;
    if (sy >= 1e-6)
    {
        rxRad = std::atan2(rotationMatrix(2, 1), rotationMatrix(2, 2));
        ryRad = std::atan2(-r20, sy);
        rzRad = std::atan2(rotationMatrix(1, 0), rotationMatrix(0, 0));
    }
    else
    {
        rxRad = std::atan2(-rotationMatrix(1, 2), rotationMatrix(1, 1));
        ryRad = std::atan2(-r20, sy);
    }

    RobotOsgModelLoadOptions options;
    options.modelId = id;
    options.displayName = name.isEmpty() ? tr("点位") : name;
    options.kind = RobotOsgModelKind::PoseWaypoint;
    options.skipContentCentering = true;
    options.skipAutoFrame = true;
    options.hasInitialPosition = true;
    options.initialPositionX = translation.x();
    options.initialPositionY = translation.y();
    options.initialPositionZ = translation.z();
    options.hasInitialRotation = true;
    options.initialRotationX = osg::RadiansToDegrees(rxRad);
    options.initialRotationY = osg::RadiansToDegrees(ryRad);
    options.initialRotationZ = osg::RadiansToDegrees(rzRad);
    if (!displayModel(axes.get(), options))
    {
        return false;
    }

    // 用完整矩阵回写，避免欧拉分解误差导致点位偏离末端。
    for (unsigned int index = 0; index < contentRoot_->getNumChildren(); ++index)
    {
        auto* wrapper = dynamic_cast<osg::MatrixTransform*>(contentRoot_->getChild(index));
        if (!wrapper)
        {
            continue;
        }
        RobotOsgSceneModelData* modelData = RobotOsgSceneModelData::fromNode(wrapper);
        if (modelData && modelData->toModelInfo().id == id)
        {
            modelData->setTransformMatrix(waypointInSceneMm);
            break;
        }
    }
    waypointArmIds_.insert(id, armId);
    return true;
}

bool RobotOsgGlCanvas::displayNode(osg::Node* node, const QString& sourcePath)
{
    RobotOsgModelLoadOptions options;
    options.sourcePath = sourcePath;
    options.kind = RobotOsgModelKind::Unknown;
    return displayModel(node, options);
}

bool RobotOsgGlCanvas::loadPointCloud(const QString& filePath)
{
    RobotOsgModelLoadOptions options;
    options.sourcePath = filePath;
    options.kind = RobotOsgModelKind::PointCloud;
    options.displayName = QFileInfo(filePath).fileName();
    return loadPointCloud(options);
}

bool RobotOsgGlCanvas::loadPointCloud(const RobotOsgModelLoadOptions& options, QString* errorMessage)
{
    if (options.sourcePath.isEmpty())
    {
        if (errorMessage)
        {
            *errorMessage = tr("点云路径为空");
        }
        return false;
    }

    RobotColoredPointCloud cloud;
    QString loadError;
    QString unitMessage;
    if (!RobotPlyPointCloudLoader::load(options.sourcePath, cloud, loadError, true, &unitMessage))
    {
        if (errorMessage)
        {
            *errorMessage = loadError;
        }
        return false;
    }
    if (!unitMessage.isEmpty())
    {
        RV_LOG_INFO(unitMessage);
    }

    osg::ref_ptr<osg::Node> node = buildOsgNodeFromColoredPointCloud(cloud);
    if (!node)
    {
        if (errorMessage)
        {
            *errorMessage = tr("无法构建点云显示节点");
        }
        return false;
    }

    configurePointCloudRendering(node.get());
    if (!displayModel(node.get(), options))
    {
        if (errorMessage)
        {
            *errorMessage = tr("点云加入场景失败");
        }
        return false;
    }

    if (contentRoot_ && contentRoot_->getNumChildren() > 0)
    {
        frameToNode(contentRoot_->getChild(contentRoot_->getNumChildren() - 1));
        update();
    }

    return true;
}

bool RobotOsgGlCanvas::hasScene() const
{
    return contentRoot_.valid() && contentRoot_->getNumChildren() > 0;
}

QString RobotOsgGlCanvas::scenePath() const
{
    return scenePath_;
}

osg::Vec3d RobotOsgGlCanvas::nextModelPosition(osg::Node* node) const
{
    osg::ComputeBoundsVisitor boundsVisitor;
    if (node)
    {
        node->accept(boundsVisitor);
    }

    const osg::BoundingBox bounds = boundsVisitor.getBoundingBox();
    const double width = bounds.valid()
        ? std::max({bounds.xMax() - bounds.xMin(), bounds.yMax() - bounds.yMin(), bounds.zMax() - bounds.zMin()})
        : 120.0;
    const double spacing = std::max(80.0, width * 0.75);
    const double x = contentRadius() + spacing + 20.0;
    return osg::Vec3d(x, 0.0, 0.0);
}

void RobotOsgGlCanvas::clearSelection()
{
    eeDragController_.detach();
    if (!selectionManager_.selectedModel())
    {
        return;
    }

    selectionManager_.clearSelection();
    update();
    Q_EMIT modelSelectionCleared();
}

osg::MatrixTransform* RobotOsgGlCanvas::findArmWrapperTransform(const QString& armId) const
{
    if (armId.isEmpty() || !contentRoot_)
    {
        return nullptr;
    }

    for (unsigned int index = 0; index < contentRoot_->getNumChildren(); ++index)
    {
        auto* wrapper = dynamic_cast<osg::MatrixTransform*>(contentRoot_->getChild(index));
        if (!wrapper)
        {
            continue;
        }
        RobotOsgSceneModelData* modelData = RobotOsgSceneModelData::fromNode(wrapper);
        if (modelData && modelData->toModelInfo().id == armId)
        {
            return wrapper;
        }
    }
    return nullptr;
}

void RobotOsgGlCanvas::syncEndEffectorGizmoForSelection(const RobotOsgModelInfo& info)
{
    if (info.isValid() && articulatedArms_.contains(info.id))
    {
        eeDragController_.attachToArm(info.id);
        return;
    }
    eeDragController_.detach();
}

osg::MatrixTransform* RobotOsgGlCanvas::findModelTransform(RobotOsgSceneModelData* modelData) const
{
    if (!modelData || !contentRoot_)
    {
        return nullptr;
    }

    for (unsigned int i = 0; i < contentRoot_->getNumChildren(); ++i)
    {
        osg::MatrixTransform* transform = dynamic_cast<osg::MatrixTransform*>(contentRoot_->getChild(i));
        if (!transform)
        {
            continue;
        }

        if (RobotOsgSceneModelData::fromNode(transform) == modelData)
        {
            return transform;
        }
    }

    return modelData->transformNode();
}

void RobotOsgGlCanvas::setModelPosition(double x, double y, double z)
{
    if (!selectionManager_.selectedModel())
    {
        return;
    }

    selectionManager_.setModelPosition(osg::Vec3d(x, y, z));
    syncSelectedModelToBackend();
    Q_EMIT modelTransformChanged(selectionManager_.selectedModelInfo());
    update();
}

void RobotOsgGlCanvas::setModelRotation(double x, double y, double z)
{
    if (!selectionManager_.selectedModel())
    {
        return;
    }

    selectionManager_.setModelRotation(osg::Vec3d(x, y, z));
    syncSelectedModelToBackend();
    Q_EMIT modelTransformChanged(selectionManager_.selectedModelInfo());
    update();
}

void RobotOsgGlCanvas::setWorldFloorGridParams(const RobotWorldFloorGridParams& params)
{
    worldFloorGridParams_ = params;
    worldFloorGridParams_.normalize();
    updateWorldFloorGrid(floorRoot_.get(), worldFloorGridParams_);
    update();
}

QList<RobotOsgModelInfo> RobotOsgGlCanvas::sceneModels() const
{
    QList<RobotOsgModelInfo> models;
    if (!contentRoot_)
    {
        return models;
    }

    for (unsigned int index = 0; index < contentRoot_->getNumChildren(); ++index)
    {
        osg::MatrixTransform* wrapper = dynamic_cast<osg::MatrixTransform*>(contentRoot_->getChild(index));
        if (!wrapper)
        {
            continue;
        }

        if (RobotOsgSceneModelData* modelData = RobotOsgSceneModelData::fromNode(wrapper))
        {
            models.push_back(modelData->toModelInfo());
        }
    }

    return models;
}

QString RobotOsgGlCanvas::selectedModelId() const
{
    const RobotOsgModelInfo info = selectionManager_.selectedModelInfo();
    return info.id;
}

bool RobotOsgGlCanvas::selectModelById(const QString& modelId)
{
    if (modelId.isEmpty() || !contentRoot_)
    {
        clearSelection();
        update();
        return false;
    }

    for (unsigned int index = 0; index < contentRoot_->getNumChildren(); ++index)
    {
        osg::MatrixTransform* wrapper = dynamic_cast<osg::MatrixTransform*>(contentRoot_->getChild(index));
        if (!wrapper)
        {
            continue;
        }

        RobotOsgSceneModelData* modelData = RobotOsgSceneModelData::fromNode(wrapper);
        if (!modelData)
        {
            continue;
        }

        if (modelData->toModelInfo().id == modelId)
        {
            selectionManager_.selectModel(modelData, wrapper);
            const RobotOsgModelInfo info = selectionManager_.selectedModelInfo();
            syncEndEffectorGizmoForSelection(info);
            Q_EMIT modelSelected(info);
            update();
            return true;
        }
    }

    return false;
}

bool RobotOsgGlCanvas::removeModelById(const QString& modelId)
{
    if (modelId.isEmpty() || !contentRoot_)
    {
        return false;
    }

    for (unsigned int index = 0; index < contentRoot_->getNumChildren(); ++index)
    {
        osg::MatrixTransform* wrapper = dynamic_cast<osg::MatrixTransform*>(contentRoot_->getChild(index));
        if (!wrapper)
        {
            continue;
        }

        RobotOsgSceneModelData* modelData = RobotOsgSceneModelData::fromNode(wrapper);
        if (!modelData || modelData->toModelInfo().id != modelId)
        {
            continue;
        }

        if (selectedModelId() == modelId)
        {
            clearSelection();
        }

        if (occtWorkspace_)
        {
            occtWorkspace_->solidStore().removeSolid(modelId.toStdString());
        }
        visualHoleManager_.removeModel(modelId);
        articulatedArms_.remove(modelId);
        waypointArmIds_.remove(modelId);
        contentRoot_->removeChild(index);
        if (!hasScene())
        {
            scenePath_.clear();
        }
        // 删除点位/模型时不自动全览，避免程序编辑时视角跳动。
        Q_EMIT sceneModelsChanged();
        update();
        return true;
    }

    return false;
}

void RobotOsgGlCanvas::clearScene()
{
    if (!contentRoot_ || contentRoot_->getNumChildren() == 0)
    {
        return;
    }

    clearSelection();
    if (occtWorkspace_)
    {
        occtWorkspace_->clear();
    }
    visualHoleManager_.clearAll();
    articulatedArms_.clear();
    waypointArmIds_.clear();
    contentRoot_->removeChildren(0, contentRoot_->getNumChildren());
    clearEeTrajectory();
    setEeTrajectoryRecording(false);
    scenePath_.clear();
    Q_EMIT sceneModelsChanged();
    update();
}

void RobotOsgGlCanvas::applyModelColor(const QString& modelId, const QColor& color)
{
    modelRenderManager_.applyModelColor(modelId, color);
    update();
}

void RobotOsgGlCanvas::applyModelTexture(const QString& modelId, const QString& imagePath)
{
    modelRenderManager_.applyModelTexture(modelId, imagePath);
    update();
}

void RobotOsgGlCanvas::clearModelRender(const QString& modelId)
{
    modelRenderManager_.clearModelRender(modelId);
    update();
}

bool RobotOsgGlCanvas::replaceModelMesh(const QString& modelId, const RobotOcctMeshData& mesh)
{
    if (modelId.isEmpty() || mesh.empty() || !contentRoot_)
    {
        return false;
    }

    for (unsigned int index = 0; index < contentRoot_->getNumChildren(); ++index)
    {
        osg::MatrixTransform* wrapper = dynamic_cast<osg::MatrixTransform*>(contentRoot_->getChild(index));
        if (!wrapper)
        {
            continue;
        }

        RobotOsgSceneModelData* modelData = RobotOsgSceneModelData::fromNode(wrapper);
        if (!modelData || modelData->toModelInfo().id != modelId)
        {
            continue;
        }

        osg::ref_ptr<osg::Node> contentNode = buildOsgNodeFromOcctMesh(mesh);
        if (!contentNode)
        {
            return false;
        }

        const int vertexCount = static_cast<int>(mesh.vertices.size() / 3);
        const int triangleCount = static_cast<int>(mesh.indices.size() / 3);
        if (!replaceSceneModelContent(wrapper, contentNode, vertexCount, triangleCount, true))
        {
            return false;
        }

        visualHoleManager_.rebuildModelOverlay(wrapper);

        Q_EMIT sceneModelsChanged();
        update();
        return true;
    }

    return false;
}

void RobotOsgGlCanvas::setModelOperationModeActive(bool active)
{
    if (modelOperationModeActive_ == active)
    {
        return;
    }

    modelOperationModeActive_ = active;
    if (modelEditController_)
    {
        modelEditController_->setActive(active);
    }
    if (active)
    {
        clearSelection();
    }
    selectionManager_.setInteractionEnabled(!modelOperationModeActive_ && !solidModelingModeActive_);
    update();
}

void RobotOsgGlCanvas::setModelOperationConfig(
    const QString& modelId,
    double primarySize,
    double depth,
    RobotOsgModelEditTool toolType,
    RobotOsgFillDirectionMode fillDirectionMode,
    RobotOsgCutInteractionMode interactionMode)
{
    if (!modelEditController_)
    {
        return;
    }

    modelEditController_->setTargetModelId(modelId);
    modelEditController_->setToolParameters(primarySize, depth);
    modelEditController_->setToolType(toolType);
    modelEditController_->setFillDirectionMode(fillDirectionMode);
    modelEditController_->setInteractionMode(interactionMode);
}

void RobotOsgGlCanvas::clearVisualHoles(const QString& modelId)
{
    if (modelId.isEmpty() || !contentRoot_)
    {
        return;
    }

    osg::MatrixTransform* wrapper = RobotOsgModelSurfacePicker::findModelWrapper(contentRoot_.get(), modelId);
    visualHoleManager_.clearHoles(modelId, wrapper);
    update();
}

void RobotOsgGlCanvas::setSolidModelingModeActive(bool active)
{
    solidModelingModeActive_ = active;
    if (active)
    {
        clearSelection();
    }
    if (!active && solidModelingController_)
    {
        solidModelingController_->setInteractionMode(RobotOsgSolidModelingController::InteractionMode::Idle);
    }
    selectionManager_.setInteractionEnabled(!solidModelingModeActive_ && !modelOperationModeActive_);
    update();
}

void RobotOsgGlCanvas::setSolidModelingTargetModelId(const QString& modelId)
{
    if (!solidModelingController_)
    {
        return;
    }

    solidModelingController_->setTargetModelId(modelId);

    osg::Matrixd shapeToWorld = osg::Matrixd::identity();
    if (contentRoot_ && !modelId.isEmpty())
    {
        for (unsigned int index = 0; index < contentRoot_->getNumChildren(); ++index)
        {
            auto* wrapper = dynamic_cast<osg::MatrixTransform*>(contentRoot_->getChild(index));
            if (!wrapper)
            {
                continue;
            }

            if (RobotOsgSceneModelData* modelData = RobotOsgSceneModelData::fromNode(wrapper))
            {
                if (QString::fromUtf8(modelData->id().c_str()) == modelId)
                {
                    osg::NodePath path;
                    path.push_back(contentRoot_.get());
                    path.push_back(wrapper);
                    if (wrapper->getNumChildren() > 0)
                    {
                        if (auto* contentOffset =
                                dynamic_cast<osg::MatrixTransform*>(wrapper->getChild(0)))
                        {
                            path.push_back(contentOffset);
                        }
                    }
                    shapeToWorld = osg::computeLocalToWorld(path);
                    break;
                }
            }
        }
    }

    solidModelingController_->setModelShapeToWorldMatrix(shapeToWorld);
}

void RobotOsgGlCanvas::setSolidModelingInteractionMode(int mode)
{
    if (!solidModelingController_)
    {
        return;
    }
    solidModelingController_->setInteractionMode(
        static_cast<RobotOsgSolidModelingController::InteractionMode>(mode));
    update();
}

void RobotOsgGlCanvas::setSolidModelingSketchTool(int tool)
{
    if (!solidModelingController_)
    {
        return;
    }
    solidModelingController_->setSketchTool(
        static_cast<RobotOsgSolidModelingController::SketchTool>(tool));
    update();
}

void RobotOsgGlCanvas::getSolidModelingViewportSketch(
    QList<QPair<QPointF, QPointF>>& lines,
    QList<QPair<QPointF, QPointF>>& rectangles,
    QList<QPair<QPointF, double>>& circles) const
{
    if (!solidModelingController_)
    {
        lines.clear();
        rectangles.clear();
        circles.clear();
        return;
    }
    lines = solidModelingController_->overlayLines();
    lines += RobotOsgSolidModelingController::tessellateArcsToLines(
        solidModelingController_->overlayArcs());
    rectangles = solidModelingController_->overlayRectangles();
    circles = solidModelingController_->overlayCircles();
}

void RobotOsgGlCanvas::syncSolidModelingSketchOverlay(
    const QList<QPair<QPointF, QPointF>>& lines,
    const QList<QPair<QPointF, QPointF>>& rectangles,
    const QList<QPair<QPointF, double>>& circles)
{
    if (!solidModelingController_)
    {
        return;
    }
    solidModelingController_->syncSketchOverlay(lines, rectangles, circles);
    update();
}

void RobotOsgGlCanvas::updateSolidModelingSketchPlaneFromSelection(
    const QString& partId,
    const QString& featureId)
{
    if (!solidModelingController_ || !occtWorkspace_ || partId.isEmpty() || featureId.isEmpty())
    {
        return;
    }
    RobotOcctPartDocument* document =
        occtWorkspace_->partStore().findDocument(partId.toStdString());
    if (!document)
    {
        return;
    }
    const auto* sketchFeature = dynamic_cast<const RobotOcctSketchFeature*>(
        document->findFeature(featureId.toStdString()));
    if (!sketchFeature)
    {
        return;
    }
    solidModelingController_->setSketchPlane(sketchFeature->sketch().plane().resolvePlacement());
}

void RobotOsgGlCanvas::frameStandardSketchPlane(int planeKindIndex)
{
    switch (planeKindIndex)
    {
    case 1:
        setStandardView(StandardView::Top);
        break;
    case 2:
        setStandardView(StandardView::Right);
        break;
    case 0:
    default:
        setStandardView(StandardView::Front);
        break;
    }
}

void RobotOsgGlCanvas::frameCustomSketchPlane(
    double ox,
    double oy,
    double oz,
    double nx,
    double ny,
    double nz,
    double xx,
    double xy,
    double xz)
{
    if (!viewer_ || !viewer_->getCamera())
    {
        return;
    }

    const gp_Ax3 plane(
        gp_Pnt(ox, oy, oz),
        gp_Dir(nx, ny, nz),
        gp_Dir(xx, xy, xz));
    if (solidModelingController_)
    {
        solidModelingController_->setSketchPlane(plane);
    }

    const osg::Matrixd shapeToWorld =
        solidModelingController_ ? solidModelingController_->modelShapeToWorldMatrix() : osg::Matrixd::identity();
    osg::Matrixd shapeRotation = shapeToWorld;
    shapeRotation.setTrans(0.0, 0.0, 0.0);

    const osg::Vec3d worldOrigin(osg::Vec3d(ox, oy, oz) * shapeToWorld);
    const osg::Vec3d worldNormal = osg::Matrixd::transform3x3(shapeRotation, osg::Vec3d(nx, ny, nz));
    const osg::Vec3d worldUp = osg::Matrixd::transform3x3(shapeRotation, osg::Vec3d(xx, xy, xz));
    const osg::Vec3d eye = worldOrigin + worldNormal * 200.0;
    viewer_->getCamera()->setViewMatrixAsLookAt(eye, worldOrigin, worldUp);
    update();
}

bool RobotOsgGlCanvas::createBlankPartModel(
    const QString& partId,
    QString& outModelId,
    QString& errorMessage)
{
    errorMessage.clear();
    if (!occtWorkspace_)
    {
        errorMessage = tr("当前工作区未初始化 CAD 环境");
        return false;
    }
    outModelId = QUuid::createUuid().toString(QUuid::WithoutBraces);

    RobotOcctMeshData mesh;
    mesh.vertices = {
        0.0f, 0.0f, 0.0f,
        1.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f};
    mesh.normals = {
        0.0f, 0.0f, 1.0f,
        0.0f, 0.0f, 1.0f,
        0.0f, 0.0f, 1.0f};
    mesh.indices = {0, 1, 2};

    osg::ref_ptr<osg::Node> sceneNode = buildOsgNodeFromOcctMesh(mesh);
    if (!sceneNode)
    {
        errorMessage = tr("无法创建空白零件网格");
        return false;
    }

    RobotOsgModelLoadOptions options;
    options.modelId = outModelId;
    options.displayName = tr("新建零件 %1").arg(partId.left(8));
    options.sourcePath = tr("空白零件");
    options.kind = RobotOsgModelKind::CadMesh;
    options.vertexCount = 3;
    options.triangleCount = 1;
    options.hasEditableSolid = true;

    if (!displayModel(sceneNode, options))
    {
        errorMessage = tr("无法显示空白零件");
        return false;
    }

    if (!occtWorkspace_->solidStore().registerPlaceholderSolid(
            outModelId.toStdString(),
            options.displayName.toStdString()))
    {
        errorMessage = tr("无法注册空白 CAD 实体");
        return false;
    }

    RobotOcctPartDocument* document =
        occtWorkspace_->partStore().findDocument(partId.toStdString());
    if (document)
    {
        document->setLinkedModelId(outModelId.toStdString());
    }

    if (solidModelingController_)
    {
        solidModelingController_->setTargetModelId(outModelId);
    }
    return true;
}

bool RobotOsgGlCanvas::rebuildSolidModelingPart(
    const QString& modelId,
    const QString& partId,
    QString& errorMessage)
{
    errorMessage.clear();
    if (!occtWorkspace_)
    {
        errorMessage = tr("当前工作区未初始化 CAD 环境");
        return false;
    }
    RobotOcctPartDocument* document = nullptr;
    if (!modelId.isEmpty())
    {
        document = occtWorkspace_->partStore().documentForModel(modelId.toStdString());
    }
    if (!document && !partId.isEmpty())
    {
        document = occtWorkspace_->partStore().findDocument(partId.toStdString());
    }
    if (!document)
    {
        errorMessage = tr("未找到零件文档");
        return false;
    }

    std::string rebuildError;
    if (!document->rebuild(rebuildError))
    {
        errorMessage = QString::fromUtf8(rebuildError.c_str());
        return false;
    }

    const std::string targetModelId = document->linkedModelId().empty()
        ? modelId.toStdString()
        : document->linkedModelId();
    if (targetModelId.empty())
    {
        errorMessage = tr("零件尚未关联场景模型，请先关联导入体");
        return false;
    }

    RobotOcctEditableSolid* solid = occtWorkspace_->solidStore().findSolid(targetModelId);
    if (!solid)
    {
        errorMessage = tr("未找到可更新的 CAD 实体");
        return false;
    }

    solid->setShape(document->body());
    if (document->body().IsNull())
    {
        return true;
    }

    RobotOcctMeshData mesh;
    if (!solid->tessellate(mesh, rebuildError))
    {
        errorMessage = QString::fromUtf8(rebuildError.c_str());
        return false;
    }

    if (!replaceModelMesh(QString::fromUtf8(targetModelId.c_str()), mesh))
    {
        errorMessage = tr("刷新场景网格失败");
        return false;
    }

    setSolidModelingTargetModelId(QString::fromUtf8(targetModelId.c_str()));
    return true;
}

bool RobotOsgGlCanvas::exportModelStep(
    const QString& modelId,
    const QString& filePath,
    QString& errorMessage)
{
    const RobotOcctEditableSolid* solid =
        occtWorkspace_ ? occtWorkspace_->solidStore().findSolid(modelId.toStdString()) : nullptr;
    if (!solid || !solid->isValid())
    {
        errorMessage = tr("未找到可编辑 CAD 实体");
        return false;
    }

    std::string error;
    if (!RobotOcctModelExporter::exportStep(solid->shape(), filePath.toStdString(), error))
    {
        errorMessage = QString::fromUtf8(error.c_str());
        return false;
    }

    return true;
}

bool RobotOsgGlCanvas::exportModelStl(
    const QString& modelId,
    const QString& filePath,
    QString& errorMessage)
{
    const RobotOcctEditableSolid* solid =
        occtWorkspace_ ? occtWorkspace_->solidStore().findSolid(modelId.toStdString()) : nullptr;
    if (!solid || !solid->isValid())
    {
        errorMessage = tr("未找到可编辑 CAD 实体");
        return false;
    }

    std::string error;
    if (!RobotOcctModelExporter::exportStl(solid->shape(), filePath.toStdString(), error))
    {
        errorMessage = QString::fromUtf8(error.c_str());
        return false;
    }

    return true;
}

void RobotOsgGlCanvas::restoreModelImportState(const QString& modelId)
{
    clearVisualHoles(modelId);
    if (modelEditController_)
    {
        modelEditController_->restoreImportStateAsync(modelId);
    }
}

void RobotOsgGlCanvas::handleOperationHover(int x, int y)
{
    if (!modelEditController_ || !modelOperationModeActive_)
    {
        return;
    }

    modelEditController_->updateHover(x, y, width(), height());
    update();
}

void RobotOsgGlCanvas::handleOperationPress(int x, int y)
{
    if (!modelEditController_ || !modelOperationModeActive_)
    {
        return;
    }

    modelEditController_->handleOperationPress(x, y, width(), height());
}

void RobotOsgGlCanvas::handleOperationMove(int x, int y)
{
    if (!modelEditController_ || !modelOperationModeActive_)
    {
        return;
    }

    modelEditController_->handleOperationMove(x, y, width(), height());
    update();
}

void RobotOsgGlCanvas::handleOperationRelease()
{
    if (!modelEditController_ || !modelOperationModeActive_)
    {
        return;
    }

    modelEditController_->handleOperationRelease();
}

void RobotOsgGlCanvas::handleSolidModelingPress(int x, int y)
{
    if (!solidModelingController_)
    {
        return;
    }
    if (solidModelingController_->handleMousePress(x, y, width(), height()))
    {
        update();
    }
}

void RobotOsgGlCanvas::handleLeftPress(int x, int y)
{
    if (!viewerReady_)
    {
        return;
    }

    if (solidModelingModeActive_ && solidModelingController_ &&
        solidModelingController_->interactionMode() != RobotOsgSolidModelingController::InteractionMode::Idle)
    {
        handleSolidModelingPress(x, y);
        return;
    }

    if (modelOperationModeActive_)
    {
        handleOperationPress(x, y);
        return;
    }

    if (eeDragController_.handleMousePress(x, y, width(), height()))
    {
        lastDragPos_ = QPoint(x, y);
        grabMouse();
        setFocus(Qt::MouseFocusReason);
        update();
        return;
    }

    if (selectionManager_.handleCompassMousePress(x, y, width(), height()))
    {
        lastDragPos_ = QPoint(x, y);
        grabMouse();
        setFocus(Qt::MouseFocusReason);
        Q_EMIT modelSelected(selectionManager_.selectedModelInfo());
        update();
        return;
    }

    const RobotOsgModelSelectionManager::PickHit hit = selectionManager_.pickAt(x, y, height());

    if (hit.target == RobotOsgModelSelectionManager::PickTarget::Model && hit.modelData)
    {
        osg::MatrixTransform* transform = findModelTransform(hit.modelData);
        selectionManager_.selectModel(hit.modelData, transform);
        const RobotOsgModelInfo info = selectionManager_.selectedModelInfo();
        syncEndEffectorGizmoForSelection(info);
        Q_EMIT modelSelected(info);
        update();
        return;
    }

    clearSelection();
}

void RobotOsgGlCanvas::handleLeftDrag(int x, int y)
{
    if (solidModelingModeActive_ && leftButtonDown_ && solidModelingController_ &&
        solidModelingController_->interactionMode() == RobotOsgSolidModelingController::InteractionMode::ViewportSketch)
    {
        if (solidModelingController_->handleMouseMove(x, y, width(), height()))
        {
            update();
        }
        return;
    }

    if (modelOperationModeActive_ && leftButtonDown_)
    {
        handleOperationMove(x, y);
        return;
    }

    if (!leftButtonDown_)
    {
        return;
    }

    if (eeDragController_.isCaptureActive())
    {
        if (eeDragController_.handleMouseDrag(x, y, width(), height()))
        {
            lastDragPos_ = QPoint(x, y);
            update();
        }
        return;
    }

    if (!selectionManager_.isCompassCaptureActive())
    {
        return;
    }

    if (selectionManager_.handleCompassMouseDrag(x, y, width(), height()))
    {
        lastDragPos_ = QPoint(x, y);
        const RobotOsgModelInfo info = selectionManager_.selectedModelInfo();
        // 轨迹点：拖动中只刷新显示/属性，松手再写回程序与数据管理器，避免列表闪烁与频繁同步。
        if (info.kind != RobotOsgModelKind::PoseWaypoint)
        {
            syncSelectedModelToBackend();
        }
        Q_EMIT modelTransformChanged(info);
        update();
    }
}

void RobotOsgGlCanvas::handleLeftRelease(int x, int y)
{
    if (solidModelingModeActive_ && leftButtonDown_ && solidModelingController_ &&
        solidModelingController_->interactionMode() == RobotOsgSolidModelingController::InteractionMode::ViewportSketch)
    {
        if (solidModelingController_->handleMouseRelease(x, y, width(), height()))
        {
            update();
        }
    }

    if (modelOperationModeActive_ && leftButtonDown_)
    {
        handleOperationRelease();
    }

    if (eeDragController_.isCaptureActive())
    {
        eeDragController_.handleMouseRelease(x, y, width(), height());
        if (mouseGrabber() == this)
        {
            releaseMouse();
        }
        update();
        return;
    }

    if (selectionManager_.isCompassCaptureActive())
    {
        selectionManager_.handleCompassMouseRelease(x, y, width(), height());
        // 罗盘松手：提交轨迹点位姿到程序/数据管理器。
        syncSelectedModelToBackend();
        Q_EMIT modelTransformChanged(selectionManager_.selectedModelInfo());
        if (mouseGrabber() == this)
        {
            releaseMouse();
        }
        update();
    }
}

void RobotOsgGlCanvas::keyPressEvent(QKeyEvent* event)
{
    if (event->key() == Qt::Key_Escape && selectionManager_.selectedModel())
    {
        clearSelection();
        event->accept();
        return;
    }

    QOpenGLWidget::keyPressEvent(event);
}

void RobotOsgGlCanvas::mouseMoveEvent(QMouseEvent* event)
{
    // 视角操作优先：编辑/建模模式下仍可用右键旋转、中键平移。
    if ((event->buttons() & Qt::RightButton) && rightButtonDown_ && viewerReady_)
    {
        if (auto* manipulator = dynamic_cast<RobotOsgTrackballManipulator*>(viewer_->getCameraManipulator()))
        {
            manipulator->rotateDrag(
                static_cast<float>(lastRotatePos_.x()),
                static_cast<float>(lastRotatePos_.y()),
                static_cast<float>(event->x()),
                static_cast<float>(event->y()),
                static_cast<float>(std::max(width(), 1)),
                static_cast<float>(std::max(height(), 1)));
            lastRotatePos_ = event->pos();
            update();
        }
        event->accept();
        return;
    }

    if ((event->buttons() & Qt::MiddleButton) && middleButtonDown_ && viewerReady_)
    {
        if (auto* manipulator = dynamic_cast<RobotOsgTrackballManipulator*>(viewer_->getCameraManipulator()))
        {
            manipulator->panDrag(
                static_cast<float>(lastPanPos_.x()),
                static_cast<float>(lastPanPos_.y()),
                static_cast<float>(event->x()),
                static_cast<float>(event->y()),
                static_cast<float>(std::max(width(), 1)),
                static_cast<float>(std::max(height(), 1)));
            lastPanPos_ = event->pos();
            update();
        }
        event->accept();
        return;
    }

    if (modelOperationModeActive_)
    {
        if (event->buttons() & Qt::LeftButton)
        {
            handleOperationMove(event->x(), event->y());
        }
        else
        {
            handleOperationHover(event->x(), event->y());
        }
        event->accept();
        return;
    }

    if (solidModelingModeActive_ && solidModelingController_ &&
        solidModelingController_->isArcDrawingActive())
    {
        if (solidModelingController_->handleMouseMove(event->x(), event->y(), width(), height()))
        {
            update();
        }
        event->accept();
        return;
    }

    if ((event->buttons() & Qt::LeftButton) && leftButtonDown_)
    {
        handleLeftDrag(event->x(), event->y());
        event->accept();
        return;
    }

    event->accept();
}

void RobotOsgGlCanvas::mousePressEvent(QMouseEvent* event)
{
    if (event->button() == Qt::LeftButton)
    {
        leftButtonDown_ = true;
        setFocus(Qt::MouseFocusReason);
        handleLeftPress(event->x(), event->y());
        event->accept();
        return;
    }

    if (event->button() == Qt::MiddleButton)
    {
        middleButtonDown_ = true;
        lastPanPos_ = event->pos();
        grabMouse();
        setFocus(Qt::MouseFocusReason);
        setCursor(Qt::SizeAllCursor);
        event->accept();
        return;
    }

    if (event->button() == Qt::RightButton)
    {
        rightButtonDown_ = true;
        lastRotatePos_ = event->pos();
        grabMouse();
        setFocus(Qt::MouseFocusReason);
        setCursor(Qt::ClosedHandCursor);
        event->accept();
        return;
    }

    event->accept();
}

void RobotOsgGlCanvas::mouseReleaseEvent(QMouseEvent* event)
{
    if (event->button() == Qt::LeftButton)
    {
        handleLeftRelease(event->x(), event->y());
        leftButtonDown_ = false;
        event->accept();
        return;
    }

    if (event->button() == Qt::MiddleButton)
    {
        middleButtonDown_ = false;
        if (!rightButtonDown_)
        {
            unsetCursor();
            if (mouseGrabber() == this)
            {
                releaseMouse();
            }
        }
        event->accept();
        return;
    }

    if (event->button() == Qt::RightButton)
    {
        rightButtonDown_ = false;
        if (!middleButtonDown_)
        {
            unsetCursor();
            if (mouseGrabber() == this)
            {
                releaseMouse();
            }
        }
        event->accept();
        return;
    }

    event->accept();
}

void RobotOsgGlCanvas::wheelEvent(QWheelEvent* event)
{
    if (!viewerReady_)
    {
        return;
    }

    auto* graphicsWindow = dynamic_cast<osgViewer::GraphicsWindowEmbedded*>(
        viewer_->getCamera()->getGraphicsContext());
    if (!graphicsWindow)
    {
        return;
    }

    const int delta = event->angleDelta().y();
    graphicsWindow->getEventQueue()->mouseScroll(
        delta > 0 ? osgGA::GUIEventAdapter::SCROLL_UP : osgGA::GUIEventAdapter::SCROLL_DOWN);
    update();
}
