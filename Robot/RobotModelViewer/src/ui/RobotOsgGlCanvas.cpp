#include "ui/RobotOsgGlCanvas.h"

#include "app/RobotAppSettings.h"

#include "data/RobotDataManager.h"

#include "device/RobotArmDevice.h"

#include "simulation/RobotArmFrameKinematics.h"

#include "device/RobotDeviceRegistry.h"

#include "io/RobotAppLogger.h"

#include "ui/osg/RobotOsgEeDragController.h"

#include "ui/RobotAppTheme.h"

#include "ui/RobotArmMeshImportHelper.h"

#include "ui/RobotOsgMeshBuilder.h"

#include "ui/osg/RobotOsgBodyFrameCompassFactory.h"

#include "ui/osg/RobotOsgWorldFloorGridFactory.h"

#include "ui/osg/RobotOsgSceneModelFactory.h"

#include "io/RobotPlyPointCloudLoader.h"



#include "io/RobotOcctModelImporter.h"

#include "solid/RobotOcctSolidStore.h"

#include "workspace/RobotOcctWorkspace.h"

#include "ui/osg/RobotOsgModelRenderManager.h"

#include "ui/osg/RobotOsgArticulatedArmBuilder.h"

#include "ui/osg/RobotOsgSceneModelData.h"

#include "core/RobotTransform3d.h"



#include <osg/ComputeBoundsVisitor>

#include <osg/MatrixTransform>

#include <osg/Node>

#include <osg/NodeVisitor>

#include "ui/osg/RobotOsgSceneUnits.h"

#include "ui/osg/RobotOsgTrackballManipulator.h"

#include "ui/osg/RobotViewportState.h"



#include <osgGA/TrackballManipulator>

#include "ui/osg/RobotOsgWorldAxesFactory.h"

#include "ui/osg/RobotOsgCadFeaturePickController.h"

#include "ui/osg/RobotOsgModelSurfacePicker.h"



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

#include <osg/CopyOp>

#include <osg/Geode>

#include <osg/Geometry>

#include <osg/Group>

#include <osg/Light>

#include <osg/LightSource>

#include <osg/LineWidth>

#include <osg/Material>

#include <osg/Matrix>

#include <osg/Point>

#include <osg/GL>

#include <osg/Shape>

#include <osg/ShapeDrawable>

#include <osg/Array>

#include <osg/Vec3d>

#include <osg/Vec4>

#include <osg/ComputeBoundsVisitor>

#include <osgDB/ReadFile>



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

    root_->setName("RobotSceneRoot");

    axesRoot_ = createWorldAxes(kWorldAxisLengthMm);

    worldFloorGridParams_ = RobotWorldFloorGridParams{};

    worldFloorGridParams_.normalize();

    floorRoot_ = createWorldFloorGrid(worldFloorGridParams_);

    floorRoot_->setName("RobotWorldFloor");

    worldRoot_ = new osg::Group;

    worldRoot_->setName("RobotWorldLayer");

    worldRoot_->addChild(floorRoot_);

    worldRoot_->addChild(axesRoot_);

    contentRoot_ = new osg::Group;

    contentRoot_->setName("RobotContentLayer");

    compassOverlayRoot_ = new osg::Group;

    compassOverlayRoot_->setName("RobotCompassOverlayRoot");

    cadPickOverlayRoot_ = new osg::Group;

    cadPickOverlayRoot_->setName("RobotCadPickOverlayRoot");

    overlayRoot_ = new osg::Group;

    overlayRoot_->setName("RobotOverlayLayer");

    overlayRoot_->addChild(compassOverlayRoot_);

    overlayRoot_->addChild(cadPickOverlayRoot_);

    eeTrajectoryRoot_ = new osg::Group;

    eeTrajectoryRoot_->setName("RobotEeTrajectoryRoot");

    polishingPathRoot_ = new osg::Group;

    polishingPathRoot_->setName("RobotPolishingPathRoot");

    pathRoot_ = new osg::Group;

    pathRoot_->setName("RobotPathLayer");

    pathRoot_->addChild(eeTrajectoryRoot_);

    pathRoot_->addChild(polishingPathRoot_);

    root_->addChild(worldRoot_);

    root_->addChild(contentRoot_);

    root_->addChild(pathRoot_);

    root_->addChild(overlayRoot_);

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

    eeDragController_.setActiveToolFrameLookup(

        [this](const QString& armId) {

            return activeToolFrameLookup_ ? activeToolFrameLookup_(armId) : RobotArmFrameEntry{};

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



    cadFeaturePickController_ = new RobotOsgCadFeaturePickController(this);

    cadFeaturePickController_->setViewer(viewer_.get(), contentRoot_.get(), cadPickOverlayRoot_.get());

    connect(cadFeaturePickController_, &RobotOsgCadFeaturePickController::cadEdgeFeaturePicked, this,

        [this](const QString& modelId, int edgeIndex) {

            Q_EMIT cadFeatureEdgePicked(modelId, edgeIndex);

            if (!cadFeaturePickContinuous_)

            {

                setCadFeaturePickMode(0, QString());

            }

        });

    connect(cadFeaturePickController_, &RobotOsgCadFeaturePickController::cadFaceFeaturePicked, this,

        [this](const QString& modelId, int faceIndex) {

            Q_EMIT cadFeatureFacePicked(modelId, faceIndex);

            if (!cadFeaturePickContinuous_)

            {

                setCadFeaturePickMode(0, QString());

            }

        });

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

    if (cadFeaturePickController_)

    {

        cadFeaturePickController_->setSolidStore(solidStore);

    }

}



void RobotOsgGlCanvas::setDeviceRegistry(RobotDeviceRegistry* registry)

{

    deviceRegistry_ = registry;

    eeDragController_.setArmDeviceLookup(

        [this](const QString& armId) {

            return deviceRegistry_ ? deviceRegistry_->armDevice(armId) : nullptr;

        });

    eeDragController_.setActiveToolFrameLookup(

        [this](const QString& armId) {

            return activeToolFrameLookup_ ? activeToolFrameLookup_(armId) : RobotArmFrameEntry{};

        });

}



void RobotOsgGlCanvas::setActiveToolFrameLookup(

    RobotOsgEeDragController::ActiveToolFrameLookup lookup)

{

    activeToolFrameLookup_ = std::move(lookup);

    eeDragController_.setActiveToolFrameLookup(

        [this](const QString& armId) {

            return activeToolFrameLookup_ ? activeToolFrameLookup_(armId) : RobotArmFrameEntry{};

        });

}



namespace

{

    /// 与 RobotOsgArticulatedArmBuilder::toOsgMatrix 互逆，平移保持毫米。

    Pose6d poseFromOsgMatrixSceneMm(const osg::Matrixd& osgMatrix)

    {

        std::array<double, 16> matrix{};

        for (int row = 0; row < 3; ++row)

        {

            for (int col = 0; col < 3; ++col)

            {

                matrix[row * 4 + col] = osgMatrix(col, row);

            }

            matrix[row * 4 + 3] = osgMatrix(3, row);

        }

        matrix[15] = 1.0;

        return RobotTransform3d(matrix).toPose();

    }



    /// OSG 行向量矩阵转列向量场景毫米矩阵，平移保持场景 mm。

    RobotTransform3d shapeToWorldSceneMmFromOsg(const osg::Matrixd& osgMatrix)

    {

        std::array<double, 16> matrix{};

        for (int row = 0; row < 3; ++row)

        {

            for (int col = 0; col < 3; ++col)

            {

                matrix[static_cast<size_t>(row * 4 + col)] = osgMatrix(col, row);

            }

            matrix[static_cast<size_t>(row * 4 + 3)] = osgMatrix(3, row);

        }

        matrix[15] = 1.0;

        return RobotTransform3d(matrix);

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

    Pose6d& outPoseMm) const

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



    outPoseMm = poseFromOsgMatrixSceneMm(waypointSceneMm);

    return true;

}



void RobotOsgGlCanvas::syncPoseWaypointTransformIfNeeded(const RobotOsgModelInfo& info)

{

    if (info.kind != RobotOsgModelKind::PoseWaypoint || info.id.isEmpty())

    {

        return;

    }



    const QString armId = waypointArmIds_.value(info.id);

    Pose6d poseMm;

    if (!tryWaypointPoseInArmBase(info.id, armId, poseMm))

    {

        return;

    }



    // 同步轨迹点数据对象上的位姿元数据（若存在）。

    if (dataManager_)

    {

        RobotDataObject object = dataManager_->objectById(info.id);

        if (object.isValid() && object.kind == RobotDataKind::TrajectoryPoint)

        {

            object.metadata.insert(QStringLiteral("X_mm"), poseMm.x);

            object.metadata.insert(QStringLiteral("Y_mm"), poseMm.y);

            object.metadata.insert(QStringLiteral("Z_mm"), poseMm.z);

            object.metadata.insert(QStringLiteral("Rx_deg"), poseMm.rx);

            object.metadata.insert(QStringLiteral("Ry_deg"), poseMm.ry);

            object.metadata.insert(QStringLiteral("Rz_deg"), poseMm.rz);

            dataManager_->upsertObject(object);

        }

    }



    Q_EMIT poseWaypointTransformed(info.id, poseMm, armId);

}



void RobotOsgGlCanvas::beginDisplayBatch()

{

    ++displayBatchDepth_;

}



void RobotOsgGlCanvas::endDisplayBatch()

{

    if (displayBatchDepth_ <= 0)

    {

        return;

    }

    --displayBatchDepth_;

    if (displayBatchDepth_ > 0)

    {

        return;

    }



    const bool lightingDirty = batchLightingDirty_;

    const bool sceneChanged = batchSceneChanged_;

    batchLightingDirty_ = false;

    batchSceneChanged_ = false;

    if (lightingDirty)

    {

        applySceneLightingState();

    }

    if (sceneChanged)

    {

        Q_EMIT sceneModelsChanged();

        update();

    }

}



void RobotOsgGlCanvas::updatePoseWaypointAxisScales()

{

    if (!viewerReady_ || !viewer_ || !contentRoot_ || waypointScaleNodes_.isEmpty())

    {

        return;

    }



    osg::Camera* camera = viewer_->getCamera();

    if (!camera)

    {

        return;

    }



    const osg::Matrixd viewMatrix = camera->getViewMatrix();

    if (!waypointScaleDirty_ && waypointScaleViewValid_)

    {

        bool viewUnchanged = true;

        for (int row = 0; row < 4 && viewUnchanged; ++row)

        {

            for (int column = 0; column < 4; ++column)

            {

                if (std::abs(viewMatrix(row, column) - waypointScaleViewMatrix_(row, column)) > 1.0e-4)

                {

                    viewUnchanged = false;

                    break;

                }

            }

        }

        if (viewUnchanged)

        {

            return;

        }

    }



    const osg::Vec3d eye = osg::Matrix::inverse(viewMatrix).getTrans();



    for (auto it = waypointScaleNodes_.cbegin(); it != waypointScaleNodes_.cend(); ++it)

    {

        const QString waypointId = it.key();

        osg::MatrixTransform* scaleNode = it.value();

        osg::MatrixTransform* wrapper = modelNodesById_.value(waypointId, nullptr);

        if (!scaleNode || !wrapper)

        {

            continue;

        }



        const osg::Vec3d worldPos = wrapper->getMatrix().getTrans();

        const double cameraDistanceMm = (eye - worldPos).length();

        const float axisLengthMm = computeWaypointAxisLengthFromCameraDistance(cameraDistanceMm);

        const float uniformScale = axisLengthMm / kRobotWaypointAxisReferenceLengthMm;

        const float appliedScale = waypointAppliedScales_.value(waypointId, -1.0f);

        if (std::abs(appliedScale - uniformScale) < 1.0e-4f)

        {

            continue;

        }

        setWorldAxesUniformScale(scaleNode, axisLengthMm);

        waypointAppliedScales_.insert(waypointId, uniformScale);

    }

    waypointScaleDirty_ = false;

    waypointScaleViewValid_ = true;

    waypointScaleViewMatrix_ = viewMatrix;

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

                    if (lightingEnabled_)

                    {

                        stateSet->setMode(GL_LIGHT_MODEL_TWO_SIDE, osg::StateAttribute::ON);

                        stateSet->setMode(GL_NORMALIZE, osg::StateAttribute::ON);

                    }

                    continue;

                }



                if (dynamic_cast<osg::ShapeDrawable*>(drawable))

                {

                    osg::StateSet* stateSet = drawable->getOrCreateStateSet();

                    stateSet->setMode(

                        GL_LIGHTING,

                        lightingEnabled_ ? osg::StateAttribute::ON : osg::StateAttribute::OFF);

                    if (lightingEnabled_)

                    {

                        stateSet->setMode(GL_LIGHT_MODEL_TWO_SIDE, osg::StateAttribute::ON);

                        stateSet->setMode(GL_NORMALIZE, osg::StateAttribute::ON);

                    }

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



    updatePoseWaypointAxisScales();

    viewer_->frame();

}



void RobotOsgGlCanvas::configurePointCloudRendering(osg::Node* node)

{

    if (!node)

    {

        return;

    }



    osg::ComputeBoundsVisitor boundsVisitor;

    node->accept(boundsVisitor);

    const float pointSize = pointSizeForBounds(boundsVisitor.getBoundingBox());



    struct PointCloudVisitor : public osg::NodeVisitor

    {

        explicit PointCloudVisitor(float size)

            : osg::NodeVisitor(osg::NodeVisitor::TRAVERSE_ALL_CHILDREN)

            , pointSize_(size)

        {

        }



        void apply(osg::Geode& geode) override

        {

            bool hasPoints = false;

            for (unsigned int i = 0; i < geode.getNumDrawables(); ++i)

            {

                osg::Geometry* geometry = geode.getDrawable(i)->asGeometry();

                if (!geometry || !geometryUsesPoints(geometry))

                {

                    continue;

                }

                hasPoints = true;

                geometry->setUseDisplayList(false);

                geometry->setUseVertexBufferObjects(true);



                osg::StateSet* stateSet = geometry->getOrCreateStateSet();

                stateSet->setMode(

                    GL_LIGHTING,

                    osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);

                stateSet->setAttribute(new osg::Point(pointSize_), osg::StateAttribute::ON);

            }

            if (hasPoints)

            {

                geode.setName("RobotPointCloudGeode");

            }

        }



        float pointSize_ = 2.0f;

    };



    PointCloudVisitor visitor(pointSize);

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



namespace

{

    RobotViewportState viewportStateFromManipulator(const osgGA::TrackballManipulator* manipulator)

    {

        RobotViewportState state;

        if (!manipulator)

        {

            return state;

        }



        const osg::Vec3d center = manipulator->getCenter();

        const osg::Quat rotation = manipulator->getRotation();

        state.centerX = center.x();

        state.centerY = center.y();

        state.centerZ = center.z();

        state.rotationX = rotation.x();

        state.rotationY = rotation.y();

        state.rotationZ = rotation.z();

        state.rotationW = rotation.w();

        state.distance = manipulator->getDistance();

        state.valid = true;

        return state;

    }

}



bool RobotOsgGlCanvas::viewportStatesEqual(const RobotViewportState& a, const RobotViewportState& b)

{

    if (!a.valid || !b.valid)

    {

        return a.valid == b.valid;

    }



    constexpr double kEps = 1e-6;

    const auto nearEqual = [kEps](double x, double y) { return std::abs(x - y) <= kEps; };

    return nearEqual(a.centerX, b.centerX) && nearEqual(a.centerY, b.centerY) && nearEqual(a.centerZ, b.centerZ) &&

        nearEqual(a.rotationX, b.rotationX) && nearEqual(a.rotationY, b.rotationY) &&

        nearEqual(a.rotationZ, b.rotationZ) && nearEqual(a.rotationW, b.rotationW) &&

        nearEqual(a.distance, b.distance);

}



RobotViewportState RobotOsgGlCanvas::captureViewportState() const

{

    if (!viewerReady_ || !viewer_)

    {

        return RobotViewportState{};

    }

    return viewportStateFromManipulator(

        dynamic_cast<osgGA::TrackballManipulator*>(viewer_->getCameraManipulator()));

}



void RobotOsgGlCanvas::applyViewportState(const RobotViewportState& state)

{

    if (!state.valid || !viewerReady_ || !viewer_)

    {

        return;

    }



    auto* manipulator = dynamic_cast<osgGA::TrackballManipulator*>(viewer_->getCameraManipulator());

    if (!manipulator)

    {

        return;

    }



    manipulator->setCenter(osg::Vec3d(state.centerX, state.centerY, state.centerZ));

    manipulator->setRotation(osg::Quat(state.rotationX, state.rotationY, state.rotationZ, state.rotationW));

    manipulator->setDistance(std::max(state.distance, kMinViewDistanceMm * 0.2));

    update();

}



void RobotOsgGlCanvas::beginViewDrag()

{

    viewDragActive_ = true;

    viewDragStartState_ = captureViewportState();

}



void RobotOsgGlCanvas::endViewDrag()

{

    if (!viewDragActive_)

    {

        return;

    }



    viewDragActive_ = false;

    const RobotViewportState endState = captureViewportState();

    if (!viewportStatesEqual(viewDragStartState_, endState))

    {

        Q_EMIT viewportGestureEnded(viewDragStartState_, endState, RobotViewportUndoMerge::Discrete);

    }

    viewDragStartState_ = RobotViewportState{};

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



bool RobotOsgGlCanvas::displayModel(

    osg::Node* node,

    const RobotOsgModelLoadOptions& options,

    bool notifySceneChange)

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



    if (notifySceneChange)

    {

        clearSelection();

    }

    contentRoot_->addChild(modelRoot);

    if (RobotOsgSceneModelData* modelData = RobotOsgSceneModelData::fromNode(modelRoot.get()))

    {

        registerModelNode(modelData->toModelInfo().id, modelRoot.get());

    }

    scenePath_ = resolvedOptions.sourcePath;

    if (displayBatchDepth_ > 0)

    {

        batchSceneChanged_ = true;

        if (resolvedOptions.kind == RobotOsgModelKind::PoseWaypoint)

        {

            waypointScaleDirty_ = true;

        }

        else if (resolvedOptions.kind != RobotOsgModelKind::PointCloud)

        {

            batchLightingDirty_ = true;

        }

        return true;

    }

    if (resolvedOptions.kind != RobotOsgModelKind::PointCloud)

    {

        applySceneLightingState();

    }

    if (notifySceneChange && !resolvedOptions.skipAutoFrame)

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

    if (notifySceneChange)

    {

        Q_EMIT sceneModelsChanged();

        update();

    }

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



    prepareArmMeshesForDisplay(*arm);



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



namespace

{

osg::Vec3d previewPositionSceneMm(const Pose6d& pose)

{

    return RobotOsgArticulatedArmBuilder::toOsgMatrixSceneMm(RobotTransform3d::fromPose(pose)).getTrans();

}



osg::ref_ptr<osg::Node> createPreviewPathLines(

    const std::vector<Pose6d>& posesMm,

    bool showAxisX,

    bool showAxisY,

    bool showAxisZ,

    bool showPathLines)

{

    osg::ref_ptr<osg::Vec3Array> vertices = new osg::Vec3Array;

    osg::ref_ptr<osg::Vec4Array> colors = new osg::Vec4Array;

    const osg::Vec4 pathColor(1.0f, 0.62f, 0.08f, 1.0f);

    const osg::Vec4 axisXColor(0.92f, 0.18f, 0.18f, 1.0f);

    const osg::Vec4 axisYColor(0.22f, 0.86f, 0.28f, 1.0f);

    const osg::Vec4 axisZColor(0.22f, 0.48f, 0.95f, 1.0f);

    constexpr double kPreviewAxisLengthMm = 16.0;



    auto appendLine = [&](const osg::Vec3d& start, const osg::Vec3d& end, const osg::Vec4& color) {

        vertices->push_back(osg::Vec3(

            static_cast<float>(start.x()),

            static_cast<float>(start.y()),

            static_cast<float>(start.z())));

        vertices->push_back(osg::Vec3(

            static_cast<float>(end.x()),

            static_cast<float>(end.y()),

            static_cast<float>(end.z())));

        colors->push_back(color);

        colors->push_back(color);

    };



    for (size_t index = 0; index < posesMm.size(); ++index)

    {

        const osg::Matrixd pose = RobotOsgArticulatedArmBuilder::toOsgMatrixSceneMm(

            RobotTransform3d::fromPose(posesMm[index]));

        const osg::Vec3d origin = pose.getTrans();

        if (showPathLines && index + 1 < posesMm.size())

        {

            const osg::Vec3d next = previewPositionSceneMm(posesMm[index + 1]);

            if ((next - origin).length() >= 0.2)

            {

                appendLine(origin, next, pathColor);

            }

        }



        auto appendAxis = [&](const osg::Vec3d& localAxis, const osg::Vec4& color) {

            const osg::Vec3d direction = osg::Vec3d(pose.preMult(localAxis)) - origin;

            if (direction.length2() < 1.0e-8)

            {

                return;

            }

            appendLine(origin, origin + direction * kPreviewAxisLengthMm, color);

        };

        if (showAxisX)

        {

            appendAxis(osg::Vec3d(1.0, 0.0, 0.0), axisXColor);

        }

        if (showAxisY)

        {

            appendAxis(osg::Vec3d(0.0, 1.0, 0.0), axisYColor);

        }

        if (showAxisZ)

        {

            appendAxis(osg::Vec3d(0.0, 0.0, 1.0), axisZColor);

        }

    }



    if (vertices->empty())

    {

        return nullptr;

    }



    osg::ref_ptr<osg::Geometry> geometry = new osg::Geometry;

    geometry->setVertexArray(vertices.get());

    geometry->setColorArray(colors.get(), osg::Array::BIND_PER_VERTEX);

    geometry->addPrimitiveSet(new osg::DrawArrays(

        GL_LINES,

        0,

        static_cast<int>(vertices->size())));

    geometry->setUseDisplayList(false);

    geometry->setUseVertexBufferObjects(true);

    osg::ref_ptr<osg::Geode> lineGeode = new osg::Geode;

    lineGeode->setName("RobotPreviewPathLines");

    lineGeode->addDrawable(geometry.get());

    osg::StateSet* stateSet = lineGeode->getOrCreateStateSet();

    stateSet->setMode(GL_LIGHTING, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);

    stateSet->setMode(GL_DEPTH_TEST, osg::StateAttribute::ON);

    stateSet->setAttributeAndModes(new osg::LineWidth(2.0f), osg::StateAttribute::ON);

    return lineGeode;

}

} // namespace



void RobotOsgGlCanvas::setPolishingPathPreview(

    const std::vector<Pose6d>& posesMm,

    bool showAxisX,

    bool showAxisY,

    bool showAxisZ,

    bool showPathLines)

{

    if (!polishingPathRoot_)

    {

        return;

    }

    polishingPathRoot_->removeChildren(0, polishingPathRoot_->getNumChildren());

    if (!posesMm.empty())

    {

        if (osg::ref_ptr<osg::Node> lines = createPreviewPathLines(

                posesMm,

                showAxisX,

                showAxisY,

                showAxisZ,

                showPathLines))

        {

            polishingPathRoot_->addChild(lines.get());

        }

    }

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

    const RobotArmFrameEntry toolFrame =

        activeToolFrameLookup_ ? activeToolFrameLookup_(armId) : RobotArmFrameEntry{};

    const bool hasTool =

        !toolFrame.id.isEmpty() && toolFrame.kind == RobotArmFrameKind::Tool;

    osg::Matrixd eeInSceneMm;

    if (!handles.linkTransforms.empty() && handles.linkTransforms.back())

    {

        const osg::MatrixList worldMats = handles.linkTransforms.back()->getWorldMatrices();

        const osg::Matrixd flangeScene = !worldMats.empty()

            ? worldMats.front()

            : handles.linkTransforms.back()->getMatrix();

        if (hasTool)

        {

            const osg::Matrixd toolInFlangeMm =

                RobotOsgArticulatedArmBuilder::toOsgMatrixSceneMm(

                    RobotTransform3d::fromPose(toolFrame.poseInFlange));

            eeInSceneMm = toolInFlangeMm * flangeScene;

        }

        else

        {

            eeInSceneMm = flangeScene;

        }

    }

    else

    {

        osg::MatrixTransform* wrapper = findArmWrapperTransform(armId);

        const osg::Matrixd armWrapperMm = wrapper ? wrapper->getMatrix() : osg::Matrixd();

        const osg::Matrixd displayRootMm = handles.displayRoot

            ? handles.displayRoot->getMatrix()

            : osg::Matrixd();

        const Pose6d tcpInBase = hasTool

            ? RobotArmFrameKinematics::toolTcpPoseInBase(arm->endEffectorPose(), toolFrame)

            : arm->endEffectorPose();

        const osg::Matrixd eeInBaseMm =

            RobotOsgArticulatedArmBuilder::toOsgMatrixSceneMm(

                RobotTransform3d::fromPose(tcpInBase));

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



osg::Group* RobotOsgGlCanvas::sharedWaypointAxes()

{

    if (!sharedWaypointAxes_)

    {

        sharedWaypointAxes_ = createWorldAxes(kRobotWaypointAxisReferenceLengthMm);

        sharedWaypointAxes_->setName("RobotSharedWaypointAxes");

        sharedWaypointAxes_->setDataVariance(osg::Object::STATIC);

    }

    return sharedWaypointAxes_.get();

}



void RobotOsgGlCanvas::registerModelNode(const QString& id, osg::MatrixTransform* wrapper)

{

    if (id.isEmpty() || !wrapper)

    {

        return;

    }

    modelNodesById_.insert(id, wrapper);

}



void RobotOsgGlCanvas::unregisterModelNode(const QString& id)

{

    modelNodesById_.remove(id);

}



osg::MatrixTransform* RobotOsgGlCanvas::modelNodeById(const QString& id)

{

    if (id.isEmpty() || !contentRoot_)

    {

        return nullptr;

    }

    if (osg::MatrixTransform* cached = modelNodesById_.value(id, nullptr))

    {

        return cached;

    }

    for (unsigned int index = 0; index < contentRoot_->getNumChildren(); ++index)

    {

        auto* candidate = dynamic_cast<osg::MatrixTransform*>(contentRoot_->getChild(index));

        if (!candidate)

        {

            continue;

        }

        RobotOsgSceneModelData* modelData = RobotOsgSceneModelData::fromNode(candidate);

        if (modelData && modelData->toModelInfo().id == id)

        {

            registerModelNode(id, candidate);

            return candidate;

        }

    }

    return nullptr;

}



bool RobotOsgGlCanvas::displayPoseWaypoint(

    const QString& id,

    const QString& name,

    const Pose6d& poseMm,

    const QString& armId,

    bool notifySceneChange)

{

    if (id.isEmpty() || !contentRoot_)

    {

        return false;

    }



    removeModelById(id, false);



    osg::ref_ptr<osg::MatrixTransform> axes = new osg::MatrixTransform;

    axes->setName(kRobotWaypointAxesScaleNodeName);

    // 轴几何只有一份且保持静止。每个点只用自己的变换节点做位姿和缩放。

    axes->addChild(sharedWaypointAxes());

    waypointScaleNodes_.insert(id, axes.get());

    waypointAppliedScales_.remove(id);



    const osg::Matrixd waypointInSceneMm = computePoseWaypointSceneMatrix(poseMm, armId);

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

    options.vertexCount = 0;

    options.triangleCount = 0;

    if (!displayModel(axes.get(), options, notifySceneChange))

    {

        return false;

    }



    // 用完整矩阵回写，避免欧拉分解误差导致点位偏离末端。

    if (osg::MatrixTransform* wrapper = modelNodeById(id))

    {

        if (RobotOsgSceneModelData* modelData = RobotOsgSceneModelData::fromNode(wrapper))

        {

            modelData->setTransformMatrix(waypointInSceneMm);

        }

    }

    waypointArmIds_.insert(id, armId);

    return true;

}



int RobotOsgGlCanvas::displayPoseWaypoints(

    const std::vector<QString>& ids,

    const std::vector<QString>& names,

    const std::vector<Pose6d>& posesMm,

    const QString& armId)

{

    const size_t count = std::min(ids.size(), std::min(names.size(), posesMm.size()));

    beginDisplayBatch();

    int added = 0;

    for (size_t index = 0; index < count; ++index)

    {

        if (displayPoseWaypoint(ids[index], names[index], posesMm[index], armId, false))

        {

            ++added;

        }

    }

    endDisplayBatch();

    return added;

}



int RobotOsgGlCanvas::removePoseWaypoints(const std::vector<QString>& ids)

{

    beginDisplayBatch();

    int removed = 0;

    for (const QString& id : ids)

    {

        if (removeModelById(id, false))

        {

            ++removed;

        }

    }

    endDisplayBatch();

    return removed;

}



bool RobotOsgGlCanvas::updatePoseWaypointPose(

    const QString& id,

    const Pose6d& poseMm,

    const QString& armId)

{

    osg::MatrixTransform* wrapper = modelNodeById(id);

    if (!wrapper)

    {

        return false;

    }

    RobotOsgSceneModelData* modelData = RobotOsgSceneModelData::fromNode(wrapper);

    if (!modelData)

    {

        return false;

    }

    const QString boundArmId = armId.isEmpty() ? waypointArmIds_.value(id) : armId;

    modelData->setTransformMatrix(computePoseWaypointSceneMatrix(poseMm, boundArmId));

    if (!armId.isEmpty())

    {

        waypointArmIds_.insert(id, armId);

    }

    update();

    return true;

}



osg::Matrixd RobotOsgGlCanvas::computePoseWaypointSceneMatrix(

    const Pose6d& poseMm,

    const QString& armId) const

{

    const osg::Matrixd eeInBaseMm =

        RobotOsgArticulatedArmBuilder::toOsgMatrixSceneMm(RobotTransform3d::fromPose(poseMm));

    if (armId.isEmpty() || !articulatedArms_.contains(armId))

    {

        return eeInBaseMm;

    }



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

    return eeInBaseMm * armBaseMm;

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



QHash<QString, RobotTransform3d> RobotOsgGlCanvas::modelShapeToWorldSceneMm() const

{

    QHash<QString, RobotTransform3d> transforms;

    if (!contentRoot_)

    {

        return transforms;

    }



    for (unsigned int index = 0; index < contentRoot_->getNumChildren(); ++index)

    {

        auto* wrapper = dynamic_cast<osg::MatrixTransform*>(contentRoot_->getChild(index));

        if (!wrapper)

        {

            continue;

        }



        RobotOsgSceneModelData* modelData = RobotOsgSceneModelData::fromNode(wrapper);

        if (!modelData)

        {

            continue;

        }



        const RobotOsgModelInfo info = modelData->toModelInfo();

        if (!info.isValid() || info.kind == RobotOsgModelKind::PoseWaypoint)

        {

            continue;

        }



        transforms.insert(

            info.id,

            shapeToWorldSceneMmFromOsg(RobotOsgModelSurfacePicker::computeModelShapeToWorldMatrix(wrapper)));

    }



    return transforms;

}



QString RobotOsgGlCanvas::selectedModelId() const

{

    const RobotOsgModelInfo info = selectionManager_.selectedModelInfo();

    return info.id;

}



bool RobotOsgGlCanvas::setModelVisible(const QString& modelId, bool visible)

{

    osg::MatrixTransform* wrapper = modelNodeById(modelId);

    if (!wrapper || !contentRoot_)

    {

        return false;

    }

    wrapper->setNodeMask(visible ? ~0u : 0u);

    update();

    return true;

}



bool RobotOsgGlCanvas::selectModelById(const QString& modelId)

{

    if (modelId.isEmpty() || !contentRoot_)

    {

        clearSelection();

        update();

        return false;

    }



    if (osg::MatrixTransform* wrapper = modelNodeById(modelId))

    {

        if (RobotOsgSceneModelData* modelData = RobotOsgSceneModelData::fromNode(wrapper))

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



bool RobotOsgGlCanvas::removeModelById(const QString& modelId, bool notifySceneChange)

{

    if (modelId.isEmpty() || !contentRoot_)

    {

        return false;

    }



    osg::MatrixTransform* wrapper = modelNodeById(modelId);

    if (!wrapper)

    {

        for (unsigned int index = 0; index < contentRoot_->getNumChildren(); ++index)

        {

            auto* candidate = dynamic_cast<osg::MatrixTransform*>(contentRoot_->getChild(index));

            if (!candidate)

            {

                continue;

            }

            RobotOsgSceneModelData* modelData = RobotOsgSceneModelData::fromNode(candidate);

            if (modelData && modelData->toModelInfo().id == modelId)

            {

                wrapper = candidate;

                registerModelNode(modelId, wrapper);

                break;

            }

        }

    }

    if (!wrapper)

    {

        return false;

    }



    if (selectedModelId() == modelId)

    {

        clearSelection();

    }



    if (occtWorkspace_)

    {

        occtWorkspace_->solidStore().removeSolid(modelId.toStdString());

    }

    articulatedArms_.remove(modelId);

    waypointArmIds_.remove(modelId);

    waypointScaleNodes_.remove(modelId);

    waypointAppliedScales_.remove(modelId);

    unregisterModelNode(modelId);

    contentRoot_->removeChild(wrapper);

    if (!hasScene())

    {

        scenePath_.clear();

    }

    // 删除点位/模型时不自动全览，避免程序编辑时视角跳动。

    if (displayBatchDepth_ > 0)

    {

        batchSceneChanged_ = true;

        waypointScaleDirty_ = true;

    }

    else if (notifySceneChange)

    {

        Q_EMIT sceneModelsChanged();

        update();

    }

    return true;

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

    articulatedArms_.clear();

    waypointArmIds_.clear();

    modelNodesById_.clear();

    waypointScaleNodes_.clear();

    waypointAppliedScales_.clear();

    waypointScaleDirty_ = true;

    waypointScaleViewValid_ = false;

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



        Q_EMIT sceneModelsChanged();

        update();

        return true;

    }



    return false;

}



void RobotOsgGlCanvas::updateCadFeaturePickTargetMatrix(const QString& modelId)

{

    if (!cadFeaturePickController_ || modelId.isEmpty() || !contentRoot_)

    {

        return;

    }



    if (osg::MatrixTransform* wrapper = RobotOsgModelSurfacePicker::findModelWrapper(contentRoot_.get(), modelId))

    {

        cadFeaturePickController_->setModelShapeToWorldMatrix(

            RobotOsgModelSurfacePicker::computeModelShapeToWorldMatrix(wrapper));

    }

}



void RobotOsgGlCanvas::setCadFeaturePickMode(int pickKind, const QString& modelId, bool continuous)

{

    cadFeaturePickActive_ = pickKind != 0;

    cadFeaturePickContinuous_ = continuous;

    cadFeaturePickModelId_ = modelId;



    if (!cadFeaturePickController_)

    {

        return;

    }



    if (pickKind == 0)

    {

        cadFeaturePickController_->setPickMode(RobotOsgCadFeaturePickController::PickMode::Idle);

        selectionManager_.setInteractionEnabled(true);

        update();

        return;

    }



    cadFeaturePickController_->setTargetModelId(modelId);

    if (!modelId.isEmpty())

    {

        updateCadFeaturePickTargetMatrix(modelId);

    }



    const auto pickMode = pickKind == 1

        ? RobotOsgCadFeaturePickController::PickMode::Edge

        : RobotOsgCadFeaturePickController::PickMode::Face;

    cadFeaturePickController_->setPickMode(pickMode);

    selectionManager_.setInteractionEnabled(false);

    update();

}



void RobotOsgGlCanvas::handleLeftPress(int x, int y)

{

    if (!viewerReady_)

    {

        return;

    }



    if (cadFeaturePickActive_ && cadFeaturePickController_)

    {

        cadFeaturePickController_->handleMousePress(x, y, width(), height());

        update();

        return;

    }



    if (eeDragController_.handleMousePress(x, y, width(), height()))

    {

        if (const std::shared_ptr<RobotArmDevice> arm =

                deviceRegistry_ ? deviceRegistry_->armDevice(eeDragController_.activeArmId()) : nullptr)

        {

            jointDragActive_ = true;

            jointDragArmId_ = arm->id();

            jointDragStartJoints_ = arm->jointValues();

        }

        lastDragPos_ = QPoint(x, y);

        grabMouse();

        setFocus(Qt::MouseFocusReason);

        update();

        return;

    }



    if (selectionManager_.handleCompassMousePress(x, y, width(), height()))

    {

        const RobotOsgModelInfo info = selectionManager_.selectedModelInfo();

        if (info.kind == RobotOsgModelKind::PoseWaypoint)

        {

            waypointDragActive_ = true;

            waypointDragId_ = info.id;

            waypointDragArmId_ = waypointArmIds_.value(info.id);

            Pose6d startPose;

            if (tryWaypointPoseInArmBase(info.id, waypointDragArmId_, startPose))

            {

                waypointDragStartPose_ = startPose;

            }

        }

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



    // 点在模型外面：取消三维选中，并通知数据树和属性页一起清空。

    if (selectionManager_.selectedModel())

    {

        clearSelection();

    }

    else

    {

        Q_EMIT modelSelectionCleared();

    }

}



void RobotOsgGlCanvas::handleLeftDrag(int x, int y)

{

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

    if (eeDragController_.isCaptureActive())

    {

        eeDragController_.handleMouseRelease(x, y, width(), height());

        if (jointDragActive_)

        {

            if (const std::shared_ptr<RobotArmDevice> arm =

                    deviceRegistry_ ? deviceRegistry_->armDevice(jointDragArmId_) : nullptr)

            {

                const std::vector<double> afterJoints = arm->jointValues();

                if (afterJoints != jointDragStartJoints_)

                {

                    Q_EMIT armJointsGestureEnded(jointDragArmId_, jointDragStartJoints_, afterJoints);

                }

            }

            jointDragActive_ = false;

            jointDragArmId_.clear();

            jointDragStartJoints_.clear();

        }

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

        syncSelectedModelToBackend();

        Q_EMIT modelTransformChanged(selectionManager_.selectedModelInfo());

        if (waypointDragActive_)

        {

            Pose6d endPose;

            if (tryWaypointPoseInArmBase(waypointDragId_, waypointDragArmId_, endPose))

            {

                const auto poseChanged = [](const Pose6d& a, const Pose6d& b) {

                    constexpr double kEps = 1e-9;

                    return std::abs(a.x - b.x) > kEps || std::abs(a.y - b.y) > kEps ||

                        std::abs(a.z - b.z) > kEps || std::abs(a.rx - b.rx) > kEps ||

                        std::abs(a.ry - b.ry) > kEps || std::abs(a.rz - b.rz) > kEps;

                };

                if (poseChanged(waypointDragStartPose_, endPose))

                {

                    Q_EMIT poseWaypointTransformGestureEnded(

                        waypointDragId_,

                        waypointDragStartPose_,

                        endPose,

                        waypointDragArmId_);

                }

            }

            waypointDragActive_ = false;

            waypointDragId_.clear();

            waypointDragArmId_.clear();

        }

        if (mouseGrabber() == this)

        {

            releaseMouse();

        }

        update();

    }

}



void RobotOsgGlCanvas::keyPressEvent(QKeyEvent* event)

{

    if (event->key() == Qt::Key_Escape)

    {

        if (mouseGrabber() == this)

        {

            releaseMouse();

        }

        leftButtonDown_ = false;

        if (selectionManager_.selectedModel())

        {

            clearSelection();

        }

        else

        {

            Q_EMIT modelSelectionCleared();

        }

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



    if (cadFeaturePickActive_ && cadFeaturePickController_)

    {

        if (cadFeaturePickController_->handleMouseMove(event->x(), event->y(), width(), height()))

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

        beginViewDrag();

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

        beginViewDrag();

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

        endViewDrag();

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

        endViewDrag();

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



    const RobotViewportState beforeState = captureViewportState();

    const int delta = event->angleDelta().y();

    graphicsWindow->getEventQueue()->mouseScroll(

        delta > 0 ? osgGA::GUIEventAdapter::SCROLL_UP : osgGA::GUIEventAdapter::SCROLL_DOWN);

    update();

    const RobotViewportState afterState = captureViewportState();

    if (!viewportStatesEqual(beforeState, afterState))

    {

        Q_EMIT viewportGestureEnded(beforeState, afterState, RobotViewportUndoMerge::Continuous);

    }

}

