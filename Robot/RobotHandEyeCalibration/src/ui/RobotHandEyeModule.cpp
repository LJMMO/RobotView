#include "ui/RobotHandEyeModule.h"
#include "ui/RobotCalibrationSampleListDialog.h"
#include "ui/RobotPoseInputDialog.h"
#include "ui/RobotYoloDetectionResultDialog.h"
#include "ui/RobotYoloSegPanelWidget.h"
#include "ui/RobotDepthColorAlignPanelWidget.h"
#include "calibration/RobotDepthColorAligner.h"
#include "io/RobotYoloSettingsStore.h"
#include "ui/RobotYoloLoadModelDialog.h"
#include "app/RobotAppPaths.h"
#include "ui/RobotAppTheme.h"
#include "data/RobotDataManager.h"
#include "data/RobotDataObject.h"
#include "model/RobotSceneModel.h"
#include "core/RobotTransform3d.h"
#include "io/RobotAppLogger.h"
#include "io/RobotCalibrationDataLoader.h"
#include "io/RobotCalibrationResultStore.h"
#include "io/RobotCalibrationSampleStore.h"
#include "io/RobotCalibrationSettingsStore.h"
#include "io/RobotJunProject.h"

#include <opencv2/imgproc.hpp>
#include <opencv2/calib3d.hpp>

#include "events/RobotCommandEvents.h"
#include "events/RobotDataEvents.h"
#include "msg/RobotMessageTopics.h"
#include "msg/RobotPropertyPayload.h"
#include "model/RobotPointCloudModel.h"
#include "core/RobotPointCloudRigidTransform.h"
#include "filter/RobotPointCloudFilter.h"
#include "handeye/RobotHandEyeCoordAlign.h"

#include <QAbstractSpinBox>
#include <QApplication>
#include <QButtonGroup>
#include <QComboBox>
#include <QCoreApplication>
#include <QCursor>
#include <QDir>
#include <QDockWidget>
#include <QDoubleSpinBox>
#include <QEvent>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QFrame>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QJsonArray>
#include <QJsonObject>
#include <QLabel>
#include <QLineEdit>
#include <QMainWindow>
#include <QMenu>
#include <QMessageBox>
#include <QPalette>
#include <QPixmap>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QRadioButton>
#include <QRegularExpression>
#include <QScrollArea>
#include <QScrollBar>
#include <QShortcut>
#include <QVector>
#include <QSpinBox>
#include <QStackedWidget>
#include <QTabWidget>
#include <QStatusBar>
#include <QSet>
#include <QTableWidget>
#include <QTextStream>
#include <QVBoxLayout>
#include <QWheelEvent>
#include <QMouseEvent>
#include <QListWidget>

#include <QtConcurrent/QtConcurrentRun>
#include <QFutureWatcher>
#include <QUuid>

#include "vision/RobotYoloSegEngine.h"
#include "vision/RobotDepthPointCloudBuilder.h"
#include "vision/RobotYoloDepthOverlay.h"
#include "vision/RobotColorImageLoader.h"
#include "vision/RobotPclIntrinsics.h"
#include "model/RobotPointCloudModel.h"

#include <opencv2/imgcodecs.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <tuple>

namespace
{
    constexpr int kCalibrationDockMinimumWidth = 420;
    constexpr int kYoloSegDockMinimumWidth = 420;
    constexpr const char* kDataBackendRuntimeId = "__backend_runtime__";
    constexpr const char* kDataSessionId = "__backend_session__";
    constexpr const char* kDataSamplesId = "__backend_samples__";
    constexpr const char* kDataCurrentImageId = "__backend_current_image__";

    const RobotEulerType kRobotEulerTypeOptions[] = {
        RobotEulerType::FixedRxRyRz,
        RobotEulerType::DynamicRxRyRz,
        RobotEulerType::FixedRxRzRy,
        RobotEulerType::DynamicRxRzRy,
        RobotEulerType::FixedRyRxRz,
        RobotEulerType::DynamicRyRxRz,
        RobotEulerType::FixedRyRzRx,
        RobotEulerType::DynamicRyRzRx,
        RobotEulerType::FixedRzRxRy,
        RobotEulerType::DynamicRzRxRy,
        RobotEulerType::FixedRzRyRx,
        RobotEulerType::DynamicRzRyRx,
        RobotEulerType::RotationVector
    };

    QGroupBox* createGroupBox(const QString& title)
    {
        auto* group = new QGroupBox(title);
        group->setStyleSheet(
            "QGroupBox { font-weight: bold; border: 1px solid #c8c8c8; border-radius: 6px; margin-top: 10px; padding-top: 8px; }"
            "QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 4px; }");
        return group;
    }

    QDoubleSpinBox* createPoseSpin(double min, double max, int decimals = 6)
    {
        auto* spin = new QDoubleSpinBox;
        spin->setRange(min, max);
        spin->setDecimals(decimals);
        spin->setSingleStep(decimals >= 4 ? 0.0001 : (decimals <= 3 ? 1.0 : 0.01));
        spin->setKeyboardTracking(false);
        return spin;
    }

    void logCalibrationTrace(const RobotHandEyeEngine::CalibrateResult& result, bool success)
    {
        for (const QString& line : result.logLines)
        {
            if (success)
            {
                RV_LOG_INFO(line);
            }
            else if (line.contains(QStringLiteral("失败")) || line.contains(QStringLiteral("未成功")))
            {
                RV_LOG_ERROR(line);
            }
            else
            {
                RV_LOG_INFO(line);
            }
        }
    }

    void upsertDataObject(
        RobotDataManager* manager,
        const QString& id,
        RobotDataSide side,
        RobotDataKind kind,
        const QString& name,
        const QString& parentId,
        const QString& sourcePath = QString(),
        const QVariantMap& metadata = QVariantMap())
    {
        if (!manager)
        {
            return;
        }

        RobotDataObject object;
        object.id = id;
        object.name = name;
        object.side = side;
        object.kind = kind;
        object.parentId = parentId;
        object.sourcePath = sourcePath;
        object.metadata = metadata;
        manager->upsertObject(object);
    }
}

RobotHandEyeModule::RobotHandEyeModule(QWidget* parent)
    : QWidget(parent)
{
    setupCalibrationPanel();
    setupYoloSegPanel();
    setupDepthAlignPanel();
    setupImageCentralPage();
}

RobotHandEyeModule::~RobotHandEyeModule()
{
    if (imageScrollViewport_)
    {
        imageScrollViewport_->removeEventFilter(this);
    }
    if (imagePage_)
    {
        imagePage_->removeEventFilter(this);
    }
}

QString RobotHandEyeModule::moduleId() const
{
    return QStringLiteral("handeye");
}

QString RobotHandEyeModule::title() const
{
    return tr("手眼标定");
}

QWidget* RobotHandEyeModule::centralWidget()
{
    if (!centralPlaceholder_)
    {
        centralPlaceholder_ = new QWidget;
    }
    return centralPlaceholder_;
}

QWidget* RobotHandEyeModule::imagePreviewWidget() const
{
    return imagePage_;
}

bool RobotHandEyeModule::isImagePreviewAvailable() const
{
    if (previewMode_ == PreviewMode::YoloSeg)
    {
        return !yoloSourceImage_.isNull() || !yoloAnnotatedImage_.isNull() || !yoloDepthSegImage_.isNull();
    }
    if (previewMode_ == PreviewMode::DepthAlign)
    {
        return !alignPreviewImage_.isNull();
    }
    return !currentDisplayImage_.isNull();
}

QList<RobotWorkspaceModule::DockSpec> RobotHandEyeModule::docks() const
{
    DockSpec calibration;
    calibration.dockId = QStringLiteral("handeye.calibration");
    calibration.title = tr("手眼标定");
    calibration.widget = calibrationPanel_;
    calibration.area = Qt::LeftDockWidgetArea;
    calibration.preferredWidth = kCalibrationDockMinimumWidth;
    calibration.tabGroup = QStringLiteral("viewerLeft");

    DockSpec yoloSeg;
    yoloSeg.dockId = QStringLiteral("handeye.yolo");
    yoloSeg.title = tr("YOLO 分割");
    yoloSeg.widget = yoloSegPanel_;
    yoloSeg.area = Qt::LeftDockWidgetArea;
    yoloSeg.preferredWidth = kYoloSegDockMinimumWidth;
    yoloSeg.tabGroup = QStringLiteral("viewerLeft");

    DockSpec depthAlign;
    depthAlign.dockId = QStringLiteral("handeye.depthAlign");
    depthAlign.title = tr("深度图对齐");
    depthAlign.widget = depthAlignPanel_;
    depthAlign.area = Qt::LeftDockWidgetArea;
    depthAlign.preferredWidth = kYoloSegDockMinimumWidth;
    depthAlign.tabGroup = QStringLiteral("viewerLeft");
    return {calibration, yoloSeg, depthAlign};
}

void RobotHandEyeModule::setDataManager(RobotDataManager* manager)
{
    dataManager_ = manager;
    refreshDataManagerState();
}

void RobotHandEyeModule::setMessageBus(RobotMessageBus* bus)
{
    RobotWorkspaceModule::setMessageBus(bus);
    if (!messageBus())
    {
        return;
    }

    connect(this, &RobotHandEyeModule::yoloPointCloudClearRequested, this, [this]() {
        RobotCommandHandEyeClearPointCloudRequest request;
        request.clearAll = true;
        publishMessage(
            RobotMessageTopics::CommandHandEyeClearPointCloudRequest(),
            RobotPropertyPayload::make(QStringLiteral("handEyeClearPointCloud"), request));
        publishMessage(
            RobotMessageTopics::DataPointCloudRemoved(),
            RobotPropertyPayload::make(QStringLiteral("pointCloudRemoved"), QString()));
    });
    connect(this, &RobotHandEyeModule::yoloPointCloudModelReady, this,
        [this](const std::shared_ptr<RobotPointCloudModel>& model) {
            if (!model || !dataManager_ || !messageBus())
            {
                return;
            }
            const QString modelId = dataManager_->registerPointCloudModel(
                model,
                QStringLiteral("__backend_scene__"),
                true);
            if (modelId.isEmpty())
            {
                return;
            }
            RobotDataPointCloudReadyEvent event;
            event.modelId = modelId;
            publishMessage(
                RobotMessageTopics::DataPointCloudReady(),
                RobotPropertyPayload::make(QStringLiteral("pointCloudReady"), event));
        });
}

void RobotHandEyeModule::activate()
{
    if (imagePage_)
    {
        imagePage_->setFocus();
        updateImagePreview();
    }
    updateYoloPreviewViewControls();
    refreshDataManagerState();
}

void RobotHandEyeModule::initialize()
{
    initializeModule();
}

void RobotHandEyeModule::initializeModule()
{
    loadSettings();
    loadGlobalImagePoseBindings();
    loadPersistedSamples();
    loadingSettings_ = true;
    onCalibrationTypeChanged();
    loadingSettings_ = false;
    refreshDataManagerState();

    if (yoloSegPanel_)
    {
        yoloSegPanel_->setStatusText(tr("请点击「选择模型并加载」以选择 ONNX 模型"));
    }
}

void RobotHandEyeModule::refreshDataManagerState()
{
    if (!dataManager_)
    {
        return;
    }

    upsertDataObject(
        dataManager_,
        QString::fromLatin1(kDataBackendRuntimeId),
        RobotDataSide::Backend,
        RobotDataKind::Collection,
        tr("运行时数据"),
        RobotDataManager::backendRootObjectId());

    QVariantMap sessionMetadata;
    sessionMetadata.insert(QStringLiteral("标定类型"), calibrationTypeToString(currentCalibrationType()));
    sessionMetadata.insert(QStringLiteral("欧拉角类型"), robotEulerTypeDisplayName(currentRobotEulerType()));
    sessionMetadata.insert(QStringLiteral("样本数"), static_cast<int>(session_.samples().size()));
    sessionMetadata.insert(QStringLiteral("图像数"), imagePaths_.size());
    sessionMetadata.insert(QStringLiteral("当前图像"), currentImagePath_.isEmpty() ? tr("未加载") : currentImagePath_);
    upsertDataObject(
        dataManager_,
        QString::fromLatin1(kDataSessionId),
        RobotDataSide::Backend,
        RobotDataKind::Session,
        tr("标定会话"),
        QString::fromLatin1(kDataBackendRuntimeId),
        QString(),
        sessionMetadata);

    QVariantMap sampleMetadata;
    sampleMetadata.insert(QStringLiteral("样本数"), static_cast<int>(session_.samples().size()));
    upsertDataObject(
        dataManager_,
        QString::fromLatin1(kDataSamplesId),
        RobotDataSide::Backend,
        RobotDataKind::Collection,
        tr("标定样本"),
        QString::fromLatin1(kDataBackendRuntimeId),
        QString(),
        sampleMetadata);

    QSet<QString> activeSampleIds;
    for (const RobotCalibrationSample& sample : session_.samples())
    {
        const QString sampleObjectId = QStringLiteral("__backend_sample_%1__").arg(sample.id);
        activeSampleIds.insert(sampleObjectId);

        QVariantMap sampleItemMetadata;
        sampleItemMetadata.insert(QStringLiteral("角点"), sample.cornersValid ? tr("有效") : tr("无效"));
        sampleItemMetadata.insert(QStringLiteral("位姿"), sample.poseValid ? tr("有效") : tr("无效"));
        if (sample.reprojectionError > 0.0)
        {
            sampleItemMetadata.insert(
                QStringLiteral("重投影"),
                QStringLiteral("%1 px").arg(sample.reprojectionError, 0, 'f', 3));
        }
        if (!sample.status.isEmpty())
        {
            sampleItemMetadata.insert(QStringLiteral("状态"), sample.status);
        }

        upsertDataObject(
            dataManager_,
            sampleObjectId,
            RobotDataSide::Backend,
            RobotDataKind::Sample,
            tr("样本 %1").arg(sample.id),
            QString::fromLatin1(kDataSamplesId),
            sample.imagePath,
            sampleItemMetadata);
    }

    const QList<RobotDataObject> existingSampleObjects =
        dataManager_->childObjects(QString::fromLatin1(kDataSamplesId));
    for (const RobotDataObject& object : existingSampleObjects)
    {
        if (!activeSampleIds.contains(object.id))
        {
            dataManager_->removeObject(object.id);
        }
    }

    QVariantMap imageMetadata;
    imageMetadata.insert(QStringLiteral("已加载图像数"), imagePaths_.size());
    imageMetadata.insert(QStringLiteral("角点状态"), cornersDetected_ ? tr("已检测") : tr("未检测"));
    upsertDataObject(
        dataManager_,
        QString::fromLatin1(kDataCurrentImageId),
        RobotDataSide::Backend,
        RobotDataKind::RuntimeObject,
        tr("当前图像"),
        QString::fromLatin1(kDataBackendRuntimeId),
        currentImagePath_,
        imageMetadata);

}

bool RobotHandEyeModule::eventFilter(QObject* watched, QEvent* event)
{
    if (!event || !watched)
    {
        return QWidget::eventFilter(watched, event);
    }

    const QEvent::Type eventType = event->type();
    if (eventType == QEvent::Destroy || eventType == QEvent::DeferredDelete)
    {
        return QWidget::eventFilter(watched, event);
    }

    if (imageScrollViewport_ && watched == imageScrollViewport_)
    {
        if (eventType == QEvent::Wheel)
        {
            auto* wheelEvent = static_cast<QWheelEvent*>(event);
            const bool hasPreviewImage = previewMode_ == PreviewMode::YoloSeg
                ? !yoloSourceImage_.isNull()
                : (previewMode_ == PreviewMode::DepthAlign
                    ? !alignPreviewImage_.isNull()
                    : !currentDisplayImage_.isNull());
            if ((wheelEvent->modifiers() & Qt::ControlModifier) && hasPreviewImage)
            {
                const int delta = wheelEvent->angleDelta().y();
                if (delta == 0)
                {
                    return true;
                }

                const double factor = delta > 0 ? 1.1 : 1.0 / 1.1;
                const double oldZoom = imageZoomFactor_;
                imageZoomFactor_ = qBound(0.1, imageZoomFactor_ * factor, 10.0);
                if (qFuzzyCompare(imageZoomFactor_, oldZoom))
                {
                    return true;
                }

                if (!imageScroll_)
                {
                    return true;
                }

                const QPoint cursorPos = wheelEvent->pos();
                QScrollBar* horizontalBar = imageScroll_->horizontalScrollBar();
                QScrollBar* verticalBar = imageScroll_->verticalScrollBar();
                const double zoomRatio = imageZoomFactor_ / oldZoom;
                horizontalBar->setValue(static_cast<int>((horizontalBar->value() + cursorPos.x()) * zoomRatio - cursorPos.x()));
                verticalBar->setValue(static_cast<int>((verticalBar->value() + cursorPos.y()) * zoomRatio - cursorPos.y()));

                updateImagePreview();
                return true;
            }
        }

        if (eventType == QEvent::Resize)
        {
            updateImagePreview();
        }
    }

    if (imagePage_ && watched == imagePage_ && eventType == QEvent::Resize)
    {
        updateImagePreview();
    }

    if (imageLabel_ && watched == imageLabel_ && previewMode_ == PreviewMode::DepthAlign
        && alignImageView_ == AlignImageView::DepthPolygon
        && eventType == QEvent::MouseButtonPress)
    {
        auto* mouseEvent = static_cast<QMouseEvent*>(event);
        if (mouseEvent->button() == Qt::LeftButton)
        {
            handleDepthAlignClick(mouseEvent->pos(), false);
            return true;
        }
        if (mouseEvent->button() == Qt::RightButton)
        {
            handleDepthAlignClick(mouseEvent->pos(), true);
            return true;
        }
    }
    return QWidget::eventFilter(watched, event);
}

void RobotHandEyeModule::setupCalibrationPanel()
{
    calibrationPanel_ = new QWidget;
    auto* panelLayout = new QVBoxLayout(calibrationPanel_);
    panelLayout->setContentsMargins(8, 8, 8, 8);
    panelLayout->setSpacing(8);

    auto* titleLabel = new QLabel(tr("机器人手眼相机标定"));
    titleLabel->setStyleSheet("font-size: 16px; font-weight: bold; color: #1a1a1a; padding: 2px 0;");
    panelLayout->addWidget(titleLabel);

    auto* pageSwitchLayout = new QHBoxLayout;
    pageSwitchLayout->setSpacing(8);
    calibrationParamsPageButton_ = new QPushButton(tr("界面一：标定参数"));
    calibrationOperationPageButton_ = new QPushButton(tr("界面二：标定操作"));
    calibrationParamsPageButton_->setCheckable(true);
    calibrationOperationPageButton_->setCheckable(true);
    calibrationParamsPageButton_->setChecked(true);
    pageSwitchLayout->addWidget(calibrationParamsPageButton_);
    pageSwitchLayout->addWidget(calibrationOperationPageButton_);
    pageSwitchLayout->addStretch(1);
    panelLayout->addLayout(pageSwitchLayout);

    calibrationPanelStack_ = new QStackedWidget;

    auto* paramsPage = new QWidget;
    auto* paramsLayout = new QVBoxLayout(paramsPage);
    paramsLayout->setContentsMargins(0, 0, 0, 0);
    paramsLayout->setSpacing(8);

    auto* typeGroup = createGroupBox(tr("标定类型"));
    auto* typeLayout = new QVBoxLayout(typeGroup);
    eyeInHandRadio_ = new QRadioButton(tr("眼在手上 (Eye-in-Hand)"));
    eyeToHandRadio_ = new QRadioButton(tr("眼在手外 (Eye-to-Hand)"));
    eyeInHandRadio_->setChecked(true);
    auto* typeButtonGroup = new QButtonGroup(this);
    typeButtonGroup->addButton(eyeInHandRadio_);
    typeButtonGroup->addButton(eyeToHandRadio_);

    auto* typeRadioLayout = new QHBoxLayout;
    typeRadioLayout->setContentsMargins(0, 0, 0, 0);
    typeRadioLayout->setSpacing(12);
    typeRadioLayout->addWidget(eyeInHandRadio_);
    typeRadioLayout->addWidget(eyeToHandRadio_);
    typeRadioLayout->addStretch(1);
    typeLayout->addLayout(typeRadioLayout);

    typeDescriptionLabel_ = new QLabel;
    typeDescriptionLabel_->setWordWrap(true);
    typeLayout->addWidget(typeDescriptionLabel_);
    paramsLayout->addWidget(typeGroup);

    auto* boardGroup = createGroupBox(tr("标定板参数"));
    auto* boardForm = new QFormLayout(boardGroup);
    boardColsSpin_ = new QSpinBox;
    boardColsSpin_->setRange(3, 31);
    boardColsSpin_->setValue(10);
    boardRowsSpin_ = new QSpinBox;
    boardRowsSpin_->setRange(3, 31);
    boardRowsSpin_->setValue(7);
    squareSizeSpin_ = new QDoubleSpinBox;
    squareSizeSpin_->setRange(0.001, 500.0);
    squareSizeSpin_->setDecimals(4);
    squareSizeSpin_->setSingleStep(0.1);
    squareSizeSpin_->setValue(25.0);
    squareSizeSpin_->setSuffix(" mm");
    boardForm->addRow(tr("方格列数:"), boardColsSpin_);
    boardForm->addRow(tr("方格行数:"), boardRowsSpin_);
    boardForm->addRow(tr("方格边长:"), squareSizeSpin_);
    boardForm->addRow(new QLabel(tr("提示: 填写棋盘格方格数量（内角点 = 方格数 - 1）。")));
    paramsLayout->addWidget(boardGroup);

    auto* cameraGroup = createGroupBox(tr("相机内参"));
    auto* cameraForm = new QFormLayout(cameraGroup);
    fxSpin_ = createPoseSpin(1, 20000, 6);
    fySpin_ = createPoseSpin(1, 20000, 6);
    cxSpin_ = createPoseSpin(0, 10000, 6);
    cySpin_ = createPoseSpin(0, 10000, 6);
    fxSpin_->setValue(800);
    fySpin_->setValue(800);
    cxSpin_->setValue(320);
    cySpin_->setValue(240);
    cameraForm->addRow(tr("fx:"), fxSpin_);
    cameraForm->addRow(tr("fy:"), fySpin_);
    cameraForm->addRow(tr("cx:"), cxSpin_);
    cameraForm->addRow(tr("cy:"), cySpin_);
    k1Spin_ = createPoseSpin(-10, 10, 8);
    k2Spin_ = createPoseSpin(-10, 10, 8);
    p1Spin_ = createPoseSpin(-10, 10, 8);
    p2Spin_ = createPoseSpin(-10, 10, 8);
    cameraForm->addRow(tr("k1:"), k1Spin_);
    cameraForm->addRow(tr("k2:"), k2Spin_);
    cameraForm->addRow(tr("p1:"), p1Spin_);
    cameraForm->addRow(tr("p2:"), p2Spin_);
    paramsLayout->addWidget(cameraGroup);
    paramsLayout->addStretch(1);

    auto* operationPage = new QWidget;
    auto* operationLayout = new QVBoxLayout(operationPage);
    operationLayout->setContentsMargins(0, 0, 0, 0);
    operationLayout->setSpacing(8);

    auto* poseGroup = createGroupBox(tr("标定图像绑定位姿"));
    auto* poseLayout = new QVBoxLayout(poseGroup);
    poseBindingInfoLabel_ = new QLabel(tr("当前图像: 未加载"));
    poseBindingInfoLabel_->setWordWrap(true);
    poseLayout->addWidget(poseBindingInfoLabel_);

    auto* poseForm = new QFormLayout;
    robotEulerTypeCombo_ = new QComboBox;
    for (RobotEulerType eulerType : kRobotEulerTypeOptions)
    {
        robotEulerTypeCombo_->addItem(
            robotEulerTypeDisplayName(eulerType),
            static_cast<int>(eulerType));
    }
    poseForm->addRow(tr("机器人欧拉角类型:"), robotEulerTypeCombo_);

    poseXSpin_ = createPoseSpin(-5000, 5000);
    poseYSpin_ = createPoseSpin(-5000, 5000);
    poseZSpin_ = createPoseSpin(-5000, 5000);
    poseRxSpin_ = createPoseSpin(-360, 360, 4);
    poseRySpin_ = createPoseSpin(-360, 360, 4);
    poseRzSpin_ = createPoseSpin(-360, 360, 4);
    poseForm->addRow(tr("X (mm):"), poseXSpin_);
    poseForm->addRow(tr("Y (mm):"), poseYSpin_);
    poseForm->addRow(tr("Z (mm):"), poseZSpin_);
    poseForm->addRow(tr("Rx (deg):"), poseRxSpin_);
    poseForm->addRow(tr("Ry (deg):"), poseRySpin_);
    poseForm->addRow(tr("Rz (deg):"), poseRzSpin_);
    poseLayout->addLayout(poseForm);

    poseDeltaLabel_ = new QLabel(tr("相对上一张 Δ: --"));
    poseDeltaLabel_->setWordWrap(true);
    poseLayout->addWidget(poseDeltaLabel_);

    editImagePoseButton_ = new QPushButton(tr("修改标定图像位姿"));
    editImagePoseButton_->setEnabled(false);
    poseLayout->addWidget(editImagePoseButton_);
    operationLayout->addWidget(poseGroup);
    setPoseSpinsEditable(false);

    auto* actionGroup = createGroupBox(tr("标定操作"));
    auto* actionLayout = new QVBoxLayout(actionGroup);
    auto* loadImageButton = new QPushButton(tr("加载标定图像..."));
    auto* detectCornersButton = new QPushButton(tr("检测棋盘格角点"));
    auto* addSampleButton = new QPushButton(tr("添加标定样本"));
    auto* showSamplesButton = new QPushButton(tr("查看标定样本..."));
    auto* startCalibrationButton = new QPushButton(tr("开始标定"));
    startCalibrationButton->setObjectName("primaryButton");
    actionLayout->addWidget(loadImageButton);
    actionLayout->addWidget(detectCornersButton);
    actionLayout->addWidget(addSampleButton);
    actionLayout->addWidget(showSamplesButton);
    actionLayout->addWidget(startCalibrationButton);
    cornerStatusLabel_ = new QLabel(tr("角点状态: 未检测"));
    actionLayout->addWidget(cornerStatusLabel_);
    operationLayout->addWidget(actionGroup);
    operationLayout->addStretch(1);

    calibrationPanelStack_->addWidget(paramsPage);
    calibrationPanelStack_->addWidget(operationPage);
    panelLayout->addWidget(calibrationPanelStack_, 1);

    connect(calibrationParamsPageButton_, &QPushButton::clicked, this, [this]() {
        showCalibrationPanelPage(0);
    });
    connect(calibrationOperationPageButton_, &QPushButton::clicked, this, [this]() {
        showCalibrationPanelPage(1);
    });

    connect(eyeInHandRadio_, &QRadioButton::toggled, this, &RobotHandEyeModule::onCalibrationTypeChanged);
    connect(loadImageButton, &QPushButton::clicked, this, &RobotHandEyeModule::onLoadImageMenu);
    connect(detectCornersButton, &QPushButton::clicked, this, &RobotHandEyeModule::onDetectCorners);
    connect(addSampleButton, &QPushButton::clicked, this, &RobotHandEyeModule::onAddSample);
    connect(showSamplesButton, &QPushButton::clicked, this, &RobotHandEyeModule::onShowSampleList);
    connect(startCalibrationButton, &QPushButton::clicked, this, &RobotHandEyeModule::onStartCalibration);
    connect(editImagePoseButton_, &QPushButton::clicked, this, &RobotHandEyeModule::onEditImagePose);

    connect(eyeInHandRadio_, &QRadioButton::toggled, this, &RobotHandEyeModule::onSettingsChanged);
    connect(eyeToHandRadio_, &QRadioButton::toggled, this, &RobotHandEyeModule::onSettingsChanged);
    connect(boardColsSpin_, QOverload<int>::of(&QSpinBox::valueChanged), this, &RobotHandEyeModule::onSettingsChanged);
    connect(boardRowsSpin_, QOverload<int>::of(&QSpinBox::valueChanged), this, &RobotHandEyeModule::onSettingsChanged);
    connect(squareSizeSpin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &RobotHandEyeModule::onSettingsChanged);
    connect(fxSpin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &RobotHandEyeModule::onSettingsChanged);
    connect(fySpin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &RobotHandEyeModule::onSettingsChanged);
    connect(cxSpin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &RobotHandEyeModule::onSettingsChanged);
    connect(cySpin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &RobotHandEyeModule::onSettingsChanged);
    connect(k1Spin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &RobotHandEyeModule::onSettingsChanged);
    connect(k2Spin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &RobotHandEyeModule::onSettingsChanged);
    connect(p1Spin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &RobotHandEyeModule::onSettingsChanged);
    connect(p2Spin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &RobotHandEyeModule::onSettingsChanged);
    connect(robotEulerTypeCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &RobotHandEyeModule::onSettingsChanged);

    const auto poseSpinChanged = QOverload<double>::of(&QDoubleSpinBox::valueChanged);
    connect(poseXSpin_, poseSpinChanged, this, &RobotHandEyeModule::onPoseBindingChanged);
    connect(poseYSpin_, poseSpinChanged, this, &RobotHandEyeModule::onPoseBindingChanged);
    connect(poseZSpin_, poseSpinChanged, this, &RobotHandEyeModule::onPoseBindingChanged);
    connect(poseRxSpin_, poseSpinChanged, this, &RobotHandEyeModule::onPoseBindingChanged);
    connect(poseRySpin_, poseSpinChanged, this, &RobotHandEyeModule::onPoseBindingChanged);
    connect(poseRzSpin_, poseSpinChanged, this, &RobotHandEyeModule::onPoseBindingChanged);

    showCalibrationPanelPage(0);
}

void RobotHandEyeModule::showCalibrationPanelPage(int pageIndex)
{
    if (!calibrationPanelStack_)
    {
        return;
    }

    calibrationPanelStack_->setCurrentIndex(pageIndex);
    if (calibrationParamsPageButton_)
    {
        calibrationParamsPageButton_->setChecked(pageIndex == 0);
    }
    if (calibrationOperationPageButton_)
    {
        calibrationOperationPageButton_->setChecked(pageIndex == 1);
    }
}

void RobotHandEyeModule::setupYoloSegPanel()
{
    yoloSegPanel_ = new RobotYoloSegPanelWidget;
    connect(yoloSegPanel_, &RobotYoloSegPanelWidget::imageSelected, this, &RobotHandEyeModule::onYoloImageSelected);
    connect(yoloSegPanel_, &RobotYoloSegPanelWidget::folderSelected, this, &RobotHandEyeModule::onYoloFolderSelected);
    connect(yoloSegPanel_, &RobotYoloSegPanelWidget::inputModeChanged, this, &RobotHandEyeModule::onYoloInputModeChanged);
    connect(yoloSegPanel_, &RobotYoloSegPanelWidget::loadModelRequested, this, &RobotHandEyeModule::onYoloLoadModelRequested);
    connect(yoloSegPanel_, &RobotYoloSegPanelWidget::inferRequested, this, &RobotHandEyeModule::onYoloInferRequested);
    connect(yoloSegPanel_, &RobotYoloSegPanelWidget::viewDetectionResultsRequested, this, &RobotHandEyeModule::onYoloViewDetectionResults);
    connect(yoloSegPanel_, &RobotYoloSegPanelWidget::recordFlangePoseRequested, this, &RobotHandEyeModule::onYoloRecordFlangePoseRequested);
    connect(yoloSegPanel_, &RobotYoloSegPanelWidget::mergeWorkpieceCloudRequested, this, &RobotHandEyeModule::onYoloMergeWorkpieceCloudRequested);
    yoloSegPanel_->applyDefaultSampleImagesIfAvailable();
}

void RobotHandEyeModule::onYoloImageSelected(const QString& imagePath)
{
    cv::Mat bgrImage;
    QString loadError;
    RobotColorImageInfo imageInfo;
    if (!RobotColorImageLoader::loadBgrImage(imagePath, bgrImage, loadError, &imageInfo))
    {
        QMessageBox::warning(
            this,
            tr("加载失败"),
            loadError.isEmpty() ? tr("无法读取图像:\n%1").arg(imagePath) : loadError);
        return;
    }

    previewMode_ = PreviewMode::YoloSeg;
    yoloImagePath_ = imagePath;
    yoloSourceBgr_ = bgrImage;
    yoloSourceImage_ = RobotColorImageLoader::toQImage(bgrImage);
    yoloAnnotatedImage_ = QImage();
    yoloDepthSegImage_ = QImage();
    yoloImageView_ = YoloImageView::RgbSegmentation;
    yoloCurrentResult_ = RobotYoloSegResult();
    yoloAllDetections_.clear();
    yoloDetectionRemovedFlags_.clear();
    if (yoloSegPanel_)
    {
        yoloSegPanel_->clearDetectionResults();
    }
    resetImageZoom();
    updateImagePreview();
    updateYoloPreviewViewControls();
    if (imagePage_)
    {
        imagePage_->setFocus();
    }

    const int imageWidth = imageInfo.width;
    const int imageHeight = imageInfo.height;
    const QString formatNote = tr("格式：%1 | %2")
        .arg(imageInfo.formatHint)
        .arg(imageInfo.loadNote);
    yoloSegPanel_->setImageResolutionInfo(imageWidth, imageHeight, formatNote);

    const int modelWidth = yoloSegPanel_->modelInputWidth();
    const int modelHeight = yoloSegPanel_->modelInputHeight();
    const bool modelReady = yoloEngine_.isPreparedFor(modelWidth, modelHeight);
    yoloSegPanel_->syncModelPreparedState(modelReady);

    if (modelReady)
    {
        yoloSegPanel_->setStatusText(
            tr("图片 %1×%2，模型已就绪 (%3×%4)，可直接推理")
                .arg(imageWidth)
                .arg(imageHeight)
                .arg(modelWidth)
                .arg(modelHeight));
    }
    else if (!yoloSegPanel_->loadedModelPath().isEmpty())
    {
        yoloSegPanel_->setStatusText(
            tr("图片 %1×%2，请先「选择模型并加载」")
                .arg(imageWidth)
                .arg(imageHeight));
    }
    else
    {
        yoloSegPanel_->setStatusText(
            tr("图片 %1×%2，请先「选择模型并加载」")
                .arg(imageWidth)
                .arg(imageHeight));
    }

    updateStatus(tr("YOLO 图像已加载: %1 (%2×%3)")
        .arg(QFileInfo(imagePath).fileName())
        .arg(imageWidth)
        .arg(imageHeight));
}

QString RobotHandEyeModule::resolvePairedDepthPath(const QString& rgbPath) const
{
    const QFileInfo rgbInfo(rgbPath);
    if (!rgbInfo.exists())
    {
        return QString();
    }

    const QString baseName = rgbInfo.completeBaseName();
    const QString suffix = rgbInfo.suffix();
    QString depthBaseName;

    if (baseName.startsWith(QStringLiteral("rgb_"), Qt::CaseInsensitive))
    {
        depthBaseName = QStringLiteral("depth_") + baseName.mid(4);
    }
    else if (baseName.startsWith(QStringLiteral("rgb"), Qt::CaseInsensitive))
    {
        depthBaseName = QStringLiteral("depth") + baseName.mid(3);
    }
    else
    {
        depthBaseName = QStringLiteral("depth_") + baseName;
    }

    const QDir directory = rgbInfo.dir();
    const QString preferredPath = directory.filePath(depthBaseName + QStringLiteral(".") + suffix);
    if (QFileInfo::exists(preferredPath))
    {
        return preferredPath;
    }

    static const QStringList depthExtensions = {
        QStringLiteral("png"),
        QStringLiteral("jpg"),
        QStringLiteral("jpeg"),
        QStringLiteral("tif"),
        QStringLiteral("tiff"),
        QStringLiteral("bmp"),
        QStringLiteral("exr")
    };
    for (const QString& extension : depthExtensions)
    {
        const QString candidate = directory.filePath(depthBaseName + QStringLiteral(".") + extension);
        if (QFileInfo::exists(candidate))
        {
            return candidate;
        }
    }

    return QString();
}

QStringList RobotHandEyeModule::collectYoloRgbImagesFromFolder(
    const QString& folderPath,
    QMap<QString, QString>& depthByRgb,
    QString& errorMessage) const
{
    errorMessage.clear();
    depthByRgb.clear();

    QDir directory(folderPath);
    if (!directory.exists())
    {
        errorMessage = tr("文件夹不存在: %1").arg(folderPath);
        return {};
    }

    const QStringList nameFilters = {
        QStringLiteral("*.png"),
        QStringLiteral("*.jpg"),
        QStringLiteral("*.jpeg"),
        QStringLiteral("*.bmp"),
        QStringLiteral("*.tif"),
        QStringLiteral("*.tiff")
    };

    QStringList fileNames = directory.entryList(nameFilters, QDir::Files, QDir::Name);
    fileNames.removeDuplicates();
    std::sort(fileNames.begin(), fileNames.end(), [](const QString& left, const QString& right) {
        return left.localeAwareCompare(right) < 0;
    });

    QStringList rgbPaths;
    for (const QString& fileName : fileNames)
    {
        const QString lowerName = fileName.toLower();
        if (lowerName.startsWith(QStringLiteral("depth_")) || lowerName.startsWith(QStringLiteral("depth.")))
        {
            continue;
        }

        const QString rgbPath = directory.filePath(fileName);
        const QString depthPath = resolvePairedDepthPath(rgbPath);
        if (depthPath.isEmpty())
        {
            continue;
        }

        rgbPaths.push_back(rgbPath);
        depthByRgb.insert(rgbPath, depthPath);
    }

    if (rgbPaths.isEmpty())
    {
        errorMessage = tr("文件夹中未找到成对的 RGB/深度图（命名需为 rgb_* 与 depth_*）:\n%1").arg(folderPath);
    }

    return rgbPaths;
}

void RobotHandEyeModule::onYoloFolderSelected(const QString& folderPath)
{
    loadYoloFolder(folderPath);
}

void RobotHandEyeModule::loadYoloFolder(const QString& folderPath)
{
    if (!yoloSegPanel_)
    {
        return;
    }

    QMap<QString, QString> depthByRgb;
    QString errorMessage;
    const QStringList rgbPaths = collectYoloRgbImagesFromFolder(folderPath, depthByRgb, errorMessage);
    if (rgbPaths.isEmpty())
    {
        yoloSegPanel_->setFolderScanResult(folderPath, 0, 0);
        yoloSegPanel_->setStatusText(errorMessage);
        QMessageBox::warning(this, tr("加载失败"), errorMessage);
        return;
    }

    clearYoloMultiFolderState();
    yoloFolderPath_ = folderPath;
    yoloRgbPaths_ = rgbPaths;
    yoloDepthByRgb_ = depthByRgb;
    yoloResultCache_.clear();
    yoloAllDetectionsByRgb_.clear();
    yoloDetectionFlagsByRgb_.clear();

    yoloSegPanel_->setFolderScanResult(folderPath, rgbPaths.size(), depthByRgb.size());
    loadYoloFolderPoseBindings(folderPath);
    bindFanucPosesFromFolder(folderPath);
    updateYoloPoseBindingSummary();
    yoloSegPanel_->setStatusText(
        tr("已加载 %1 对 RGB/深度图，模型就绪后可批量推理").arg(rgbPaths.size()));

    loadYoloImageAtIndex(0);
    updateImageNavigationControls();
}

void RobotHandEyeModule::onYoloInputModeChanged(RobotYoloSegPanelWidget::InputMode mode)
{
    previewMode_ = PreviewMode::YoloSeg;
    Q_EMIT yoloPointCloudClearRequested();

    if (mode == RobotYoloSegPanelWidget::InputMode::MultiFolder)
    {
        yoloImagePath_.clear();
        yoloSourceImage_ = QImage();
        yoloAnnotatedImage_ = QImage();
        yoloDepthSegImage_ = QImage();
        yoloSourceBgr_ = cv::Mat();
        yoloCurrentResult_ = RobotYoloSegResult{};
        yoloAllDetections_.clear();
        yoloDetectionRemovedFlags_.clear();
        clearYoloMultiFolderState();
    }
    else
    {
        clearYoloMultiFolderState();
    }

    updateImagePreview();
    updateImageNavigationControls();
    updateYoloPreviewViewControls();
}

void RobotHandEyeModule::clearYoloMultiFolderState()
{
    yoloRgbPaths_.clear();
    yoloCurrentRgbIndex_ = -1;
    yoloFolderPath_.clear();
    yoloDepthByRgb_.clear();
    yoloResultCache_.clear();
    yoloAllDetectionsByRgb_.clear();
    yoloDetectionFlagsByRgb_.clear();
}

bool RobotHandEyeModule::loadYoloImageAtIndex(int index, bool emitPointCloud)
{
    if (index < 0 || index >= yoloRgbPaths_.size() || !yoloSegPanel_)
    {
        return false;
    }

    const QString rgbPath = yoloRgbPaths_.at(index);
    cv::Mat bgrImage;
    QString loadError;
    RobotColorImageInfo imageInfo;
    if (!RobotColorImageLoader::loadBgrImage(rgbPath, bgrImage, loadError, &imageInfo))
    {
        QMessageBox::warning(
            this,
            tr("加载失败"),
            loadError.isEmpty() ? tr("无法读取图像:\n%1").arg(rgbPath) : loadError);
        return false;
    }

    yoloCurrentRgbIndex_ = index;
    previewMode_ = PreviewMode::YoloSeg;
    yoloImagePath_ = rgbPath;
    yoloSourceBgr_ = bgrImage;
    yoloSourceImage_ = RobotColorImageLoader::toQImage(bgrImage);
    yoloAnnotatedImage_ = QImage();
    yoloDepthSegImage_ = QImage();
    yoloImageView_ = YoloImageView::RgbSegmentation;
    yoloCurrentResult_ = RobotYoloSegResult{};
    yoloAllDetections_.clear();
    yoloDetectionRemovedFlags_.clear();

    const QString depthPath = yoloDepthByRgb_.value(rgbPath);
    yoloSegPanel_->setSelectedDepthPath(depthPath);

    if (yoloResultCache_.contains(rgbPath))
    {
        restoreYoloCachedResultForCurrentImage(emitPointCloud);
    }
    else if (yoloSegPanel_)
    {
        yoloSegPanel_->clearDetectionResults();
    }

    resetImageZoom();
    updateImagePreview();
    updateYoloPreviewViewControls();
    updateImageNavigationControls();

    const QString formatNote = tr("格式：%1 | %2")
        .arg(imageInfo.formatHint)
        .arg(imageInfo.loadNote);
    yoloSegPanel_->setImageResolutionInfo(imageInfo.width, imageInfo.height, formatNote);
    yoloSegPanel_->setStatusText(
        tr("当前 %1 / %2：%3")
            .arg(index + 1)
            .arg(yoloRgbPaths_.size())
            .arg(QFileInfo(rgbPath).fileName()));

    updateStatus(tr("YOLO 多图: %1 / %2 - %3")
        .arg(index + 1)
        .arg(yoloRgbPaths_.size())
        .arg(QFileInfo(rgbPath).fileName()));
    return true;
}

void RobotHandEyeModule::applyYoloInferenceResult(const QString& rgbPath, const RobotYoloSegResult& result)
{
    yoloCurrentResult_ = result;
    yoloAllDetections_ = result.detections;
    yoloDetectionRemovedFlags_.assign(yoloAllDetections_.size(), false);
    yoloAnnotatedImage_ = RobotYoloSegEngine::toQImage(result.annotatedBgr);

    yoloResultCache_.insert(rgbPath, result);
    yoloAllDetectionsByRgb_.insert(rgbPath, yoloAllDetections_);
    yoloDetectionFlagsByRgb_.insert(rgbPath, yoloDetectionRemovedFlags_);

    if (rgbPath == yoloImagePath_ && yoloSegPanel_)
    {
        yoloSegPanel_->setInferenceResult(result, rgbPath);
        buildYoloDepthSegPreview(result);
        if (rgbPath == yoloRgbPaths_.value(yoloCurrentRgbIndex_) &&
            !(yoloSegPanel_ && yoloSegPanel_->isMultiFolderMode()))
        {
            buildAndEmitYoloPointCloud(result);
        }
    }
}

void RobotHandEyeModule::restoreYoloCachedResultForCurrentImage(bool emitPointCloud)
{
    const QString rgbPath = yoloImagePath_;
    if (rgbPath.isEmpty() || !yoloResultCache_.contains(rgbPath))
    {
        return;
    }

    const RobotYoloSegResult result = yoloResultCache_.value(rgbPath);
    yoloCurrentResult_ = result;
    yoloAllDetections_ = yoloAllDetectionsByRgb_.value(rgbPath, result.detections);
    yoloDetectionRemovedFlags_ = yoloDetectionFlagsByRgb_.value(rgbPath);
    if (yoloDetectionRemovedFlags_.size() != yoloAllDetections_.size())
    {
        yoloDetectionRemovedFlags_.assign(yoloAllDetections_.size(), false);
    }

    if (result.annotatedBgr.empty() && !yoloSourceBgr_.empty())
    {
        RobotYoloSegResult rendered = yoloCurrentResult_;
        RobotYoloSegEngine::renderAnnotatedImage(
            yoloSourceBgr_,
            rendered.detections,
            rendered.annotatedBgr);
        yoloCurrentResult_.annotatedBgr = rendered.annotatedBgr;
        yoloAnnotatedImage_ = RobotYoloSegEngine::toQImage(rendered.annotatedBgr);
    }
    else
    {
        yoloAnnotatedImage_ = RobotYoloSegEngine::toQImage(result.annotatedBgr);
    }
    if (yoloSegPanel_)
    {
        int activeCount = 0;
        for (bool removed : yoloDetectionRemovedFlags_)
        {
            if (!removed)
            {
                ++activeCount;
            }
        }
        yoloSegPanel_->setInferenceResult(result, rgbPath);
        yoloSegPanel_->updateDetectionSummary(activeCount, static_cast<int>(yoloAllDetections_.size()));
    }

    buildYoloDepthSegPreview(yoloCurrentResult_);
    if (!emitPointCloud || (yoloSegPanel_ && yoloSegPanel_->isMultiFolderMode()))
    {
        return;
    }
    buildAndEmitYoloPointCloud(yoloCurrentResult_);
}

void RobotHandEyeModule::runYoloBatchInference()
{
    if (!yoloSegPanel_ || yoloRgbPaths_.isEmpty())
    {
        return;
    }

    if (!yoloSegPanel_->isModelLoaded())
    {
        yoloSegPanel_->setStatusText(tr("请先「选择模型并加载」"));
        return;
    }

    const int modelWidth = yoloSegPanel_->modelInputWidth();
    const int modelHeight = yoloSegPanel_->modelInputHeight();
    if (!yoloEngine_.isPreparedFor(modelWidth, modelHeight))
    {
        yoloSegPanel_->setStatusText(tr("模型未就绪，请先「选择模型并加载」"));
        return;
    }

    yoloSegPanel_->setBusy(true);
    yoloSegPanel_->setStatusText(tr("批量推理中… (0 / %1)").arg(yoloRgbPaths_.size()));
    yoloDepthSegImage_ = QImage();
    updateYoloPreviewViewControls();
    Q_EMIT yoloPointCloudClearRequested();

    const RobotYoloSegParams params = yoloSegPanel_->currentParams();
    const QStringList rgbPaths = yoloRgbPaths_;
    QPointer<RobotYoloSegPanelWidget> panel = yoloSegPanel_;

    struct BatchOutcome
    {
        QMap<QString, RobotYoloSegResult> results;
        int successCount = 0;
        int failCount = 0;
        QString lastError;
    };

    auto* watcher = new QFutureWatcher<BatchOutcome>(this);
    connect(watcher, &QFutureWatcher<BatchOutcome>::finished, this, [this, watcher]() {
        BatchOutcome outcome;
        try
        {
            outcome = watcher->result();
        }
        catch (...)
        {
            outcome.lastError = tr("批量推理发生未知异常");
        }
        watcher->deleteLater();

        if (!yoloSegPanel_)
        {
            return;
        }

        yoloSegPanel_->setBusy(false);
        yoloResultCache_ = outcome.results;

        for (auto it = outcome.results.constBegin(); it != outcome.results.constEnd(); ++it)
        {
            if (it.value().success)
            {
                yoloAllDetectionsByRgb_.insert(it.key(), it.value().detections);
                yoloDetectionFlagsByRgb_.insert(
                    it.key(),
                    std::vector<bool>(it.value().detections.size(), false));
            }
        }

        if (outcome.successCount <= 0)
        {
            const QString message = outcome.lastError.isEmpty()
                ? tr("批量推理失败")
                : outcome.lastError;
            yoloSegPanel_->setStatusText(message);
            updateStatus(message);
            return;
        }

        previewMode_ = PreviewMode::YoloSeg;
        if (yoloCurrentRgbIndex_ < 0 && !yoloRgbPaths_.isEmpty())
        {
            loadYoloImageAtIndex(0);
        }
        else
        {
            restoreYoloCachedResultForCurrentImage();
            resetImageZoom();
            updateImagePreview();
            updateYoloPreviewViewControls();
        }

        RV_LOG_INFO(tr("批量推理完成：成功 %1 / %2")
            .arg(outcome.successCount)
            .arg(yoloRgbPaths_.size()));
        fuseYoloWorkpiecePointCloud();
    });

    watcher->setFuture(QtConcurrent::run([this, rgbPaths, params, panel]() {
        BatchOutcome outcome;
        int processed = 0;
        for (const QString& rgbPath : rgbPaths)
        {
            RobotYoloSegResult result;
            QString errorMessage;
            try
            {
                if (!yoloEngine_.inferFromFile(rgbPath, params, result, errorMessage))
                {
                    result.success = false;
                    result.errorMessage = errorMessage;
                }
            }
            catch (const std::exception& exception)
            {
                result.success = false;
                result.errorMessage = QString::fromUtf8(exception.what());
            }
            catch (...)
            {
                result.success = false;
                result.errorMessage = QStringLiteral("推理发生未知异常");
            }

            ++processed;
            if (result.success)
            {
                outcome.results.insert(rgbPath, result);
                ++outcome.successCount;
            }
            else
            {
                ++outcome.failCount;
                outcome.lastError = result.errorMessage;
            }

            if (panel)
            {
                const int currentProcessed = processed;
                const int total = rgbPaths.size();
                QMetaObject::invokeMethod(
                    panel,
                    [panel, currentProcessed, total]() {
                        if (panel)
                        {
                            panel->setStatusText(
                                QObject::tr("批量推理中… (%1 / %2)").arg(currentProcessed).arg(total));
                        }
                    },
                    Qt::QueuedConnection);
            }
        }
        return outcome;
    }));
}

void RobotHandEyeModule::onYoloLoadModelRequested()
{
    if (!yoloSegPanel_)
    {
        return;
    }

    RobotYoloLoadModelDialog dialog(this);
    dialog.setDefaultBrowseDirectory(RobotAppPaths::yoloOnnxBrowseDirectory());

    QString initialPath = yoloSegPanel_->loadedModelPath();
    if (initialPath.isEmpty())
    {
        initialPath = yoloEngine_.loadedModelPath();
    }
    if (initialPath.isEmpty())
    {
        initialPath = RobotAppPaths::findDefaultYoloOnnxFile();
    }
    dialog.setModelPath(initialPath);

    auto queryResolutionForPath = [this](const QString& path) {
        int modelWidth = 0;
        int modelHeight = 0;
        QString modelError;
        if (yoloEngine_.queryModelInputSize(path, modelWidth, modelHeight, modelError))
        {
            return std::make_tuple(true, modelWidth, modelHeight, QString());
        }
        return std::make_tuple(false, 0, 0, modelError);
    };

    if (!initialPath.isEmpty())
    {
        bool ok = false;
        int modelWidth = 0;
        int modelHeight = 0;
        QString modelError;
        std::tie(ok, modelWidth, modelHeight, modelError) = queryResolutionForPath(initialPath);
        if (ok)
        {
            dialog.setResolution(modelWidth, modelHeight);
        }
        else
        {
            dialog.setResolutionError(modelError);
        }
    }

    connect(&dialog, &RobotYoloLoadModelDialog::modelPathChanged, this, [&](const QString& path) {
        bool ok = false;
        int modelWidth = 0;
        int modelHeight = 0;
        QString modelError;
        std::tie(ok, modelWidth, modelHeight, modelError) = queryResolutionForPath(path);
        if (ok)
        {
            dialog.setResolution(modelWidth, modelHeight);
            dialog.setWindowTitle(tr("加载 YOLO 模型"));
        }
        else
        {
            dialog.setResolutionError(modelError);
        }
    });

    if (dialog.exec() != QDialog::Accepted)
    {
        return;
    }

    const QString modelPath = dialog.modelPath();
    const int modelWidth = dialog.inputWidth();
    const int modelHeight = dialog.inputHeight();

    if (yoloEngine_.isPreparedFor(modelWidth, modelHeight) &&
        yoloEngine_.loadedModelPath() == modelPath)
    {
        yoloSegPanel_->setModelInfo(modelPath, modelWidth, modelHeight);
        yoloSegPanel_->setModelLoaded(true);
        yoloSegPanel_->setStatusText(
            tr("模型已就绪 (%1×%2)，%3")
                .arg(modelWidth)
                .arg(modelHeight)
                .arg(!yoloImagePath_.isEmpty() ? tr("可直接推理") : tr("请选择图片")));
        updateStatus(tr("YOLO 模型已就绪: %1×%2").arg(modelWidth).arg(modelHeight));
        return;
    }

    yoloSegPanel_->setBusy(true);
    yoloSegPanel_->setStatusText(tr("正在加载模型 (%1×%2)…").arg(modelWidth).arg(modelHeight));

    QString modelError;
    const bool loaded = yoloEngine_.loadModelAndPrepare(modelPath, modelWidth, modelHeight, modelError);

    yoloSegPanel_->setBusy(false);
    if (!loaded)
    {
        yoloSegPanel_->setModelLoaded(false);
        yoloSegPanel_->setStatusText(tr("模型加载失败: %1").arg(modelError));
        updateStatus(tr("YOLO 模型加载失败: %1").arg(modelError));
        return;
    }

    yoloSegPanel_->setModelInfo(modelPath, modelWidth, modelHeight);
    yoloSegPanel_->setModelLoaded(true);
    yoloSegPanel_->setStatusText(
        tr("模型已加载 (%1×%2)，%3")
            .arg(modelWidth)
            .arg(modelHeight)
            .arg(!yoloImagePath_.isEmpty() ? tr("可直接推理") : tr("请选择图片")));
    updateStatus(tr("YOLO 模型加载成功: %1×%2").arg(modelWidth).arg(modelHeight));
}

void RobotHandEyeModule::onYoloInferRequested()
{
    if (!yoloSegPanel_)
    {
        return;
    }

    if (yoloSegPanel_->isMultiFolderMode())
    {
        runYoloBatchInference();
        return;
    }

    if (yoloImagePath_.isEmpty())
    {
        return;
    }

    if (yoloSourceImage_.isNull())
    {
        yoloSegPanel_->setStatusText(tr("请先选择图片"));
        return;
    }

    if (!yoloSegPanel_->isModelLoaded())
    {
        yoloSegPanel_->setStatusText(tr("请先「选择模型并加载」"));
        return;
    }

    const int modelWidth = yoloSegPanel_->modelInputWidth();
    const int modelHeight = yoloSegPanel_->modelInputHeight();
    if (!yoloEngine_.isPreparedFor(modelWidth, modelHeight))
    {
        yoloSegPanel_->setStatusText(tr("模型未就绪，请先「选择模型并加载」"));
        return;
    }

    yoloSegPanel_->setBusy(true);
    yoloSegPanel_->setStatusText(tr("推理中…"));
    yoloDepthSegImage_ = QImage();
    updateYoloPreviewViewControls();
    Q_EMIT yoloPointCloudClearRequested();

    const QString imagePath = yoloImagePath_;
    const RobotYoloSegParams params = yoloSegPanel_->currentParams();
    auto* watcher = new QFutureWatcher<RobotYoloSegResult>(this);
    connect(watcher, &QFutureWatcher<RobotYoloSegResult>::finished, this, [this, watcher, imagePath]() {
        RobotYoloSegResult result;
        try
        {
            result = watcher->result();
        }
        catch (const std::exception& exception)
        {
            result.success = false;
            result.errorMessage = QString::fromUtf8(exception.what());
        }
        catch (...)
        {
            result.success = false;
            result.errorMessage = tr("推理发生未知异常");
        }
        watcher->deleteLater();

        if (!yoloSegPanel_)
        {
            return;
        }

        yoloSegPanel_->setBusy(false);
        if (!result.success)
        {
            const QString message = result.errorMessage.isEmpty()
                ? tr("推理失败")
                : result.errorMessage;
            yoloSegPanel_->setStatusText(message);
            updateStatus(message);
            return;
        }

        previewMode_ = PreviewMode::YoloSeg;
        yoloCurrentResult_ = result;
        yoloAllDetections_ = result.detections;
        yoloDetectionRemovedFlags_.assign(yoloAllDetections_.size(), false);
        if (yoloSourceBgr_.empty())
        {
            QString sourceError;
            RobotColorImageLoader::loadBgrImage(imagePath, yoloSourceBgr_, sourceError);
        }
        yoloAnnotatedImage_ = RobotYoloSegEngine::toQImage(result.annotatedBgr);
        yoloSegPanel_->setInferenceResult(result, imagePath);
        yoloSegPanel_->setStatusText(
            tr("推理完成，检测到 %1 个目标").arg(static_cast<int>(result.detections.size())));
        buildYoloDepthSegPreview(result);
        buildAndEmitYoloPointCloud(result);
        resetImageZoom();
        updateImagePreview();
        updateYoloPreviewViewControls();
        if (imagePage_)
        {
            imagePage_->setFocus();
        }
        updateStatus(tr("YOLO 推理完成: %1 个目标").arg(static_cast<int>(result.detections.size())));
        RV_LOG_INFO(tr("YOLO 分割推理完成: %1 个目标").arg(static_cast<int>(result.detections.size())));
    });

    watcher->setFuture(QtConcurrent::run([this, imagePath, params]() {
        RobotYoloSegResult result;
        try
        {
            QString errorMessage;
            if (!yoloEngine_.inferFromFile(imagePath, params, result, errorMessage))
            {
                result.success = false;
                result.errorMessage = errorMessage;
            }
        }
        catch (const std::exception& exception)
        {
            result.success = false;
            result.errorMessage = QString::fromUtf8(exception.what());
        }
        catch (...)
        {
            result.success = false;
            result.errorMessage = QStringLiteral("推理发生未知异常");
        }
        return result;
    }));
}

void RobotHandEyeModule::buildYoloDepthSegPreview(const RobotYoloSegResult& result)
{
    yoloDepthSegImage_ = QImage();
    if (!yoloSegPanel_)
    {
        updateYoloPreviewViewControls();
        return;
    }

    const QString depthPath = yoloSegPanel_->selectedDepthPath();
    if (depthPath.isEmpty())
    {
        updateYoloPreviewViewControls();
        return;
    }

    cv::Mat depthImage;
    QString depthError;
    if (!RobotDepthPointCloudBuilder::loadDepthImage(depthPath, depthImage, depthError))
    {
        RV_LOG_ERROR(depthError);
        updateYoloPreviewViewControls();
        return;
    }

    if (!result.annotatedBgr.empty())
    {
        const cv::Size rgbSize = result.annotatedBgr.size();
        if (depthImage.cols != rgbSize.width || depthImage.rows != rgbSize.height)
        {
            RV_LOG_ERROR(
                tr("深度图尺寸 %1×%2 与 RGB %3×%4 不一致，无法显示深度映射")
                    .arg(depthImage.cols)
                    .arg(depthImage.rows)
                    .arg(rgbSize.width)
                    .arg(rgbSize.height));
            updateYoloPreviewViewControls();
            return;
        }
    }

    cv::Mat depthAnnotatedBgr;
    QString renderError;
    if (!RobotYoloDepthOverlay::renderDepthWithSegOverlay(
            depthImage,
            result.detections,
            depthAnnotatedBgr,
            renderError))
    {
        RV_LOG_ERROR(renderError);
        updateYoloPreviewViewControls();
        return;
    }

    yoloDepthSegImage_ = RobotYoloSegEngine::toQImage(depthAnnotatedBgr);
    yoloImageView_ = YoloImageView::DepthSegmentation;
    updateYoloPreviewViewControls();
}

namespace
{
int pointCloudStrideForImage(const cv::Mat& depthImage, int requestedStride)
{
    if (requestedStride > 1)
    {
        return requestedStride;
    }
    if (requestedStride == 1)
    {
        return 1;
    }
    const int pixels = depthImage.cols * depthImage.rows;
    return pixels >= 1500 * 1500 ? 2 : 1;
}

bool buildCameraCloudFromYolo(
    const RobotYoloSegResult& result,
    const QString& depthPath,
    const RobotPclIntrinsics& intrinsics,
    double depthScale,
    int pixelStride,
    RobotColoredPointCloud& cloud,
    std::vector<RobotPointCloudFeatureBlock>& blocks,
    QString& errorMessage,
    double* resolvedDepthScale)
{
    cloud.clear();
    blocks.clear();
    errorMessage.clear();
    if (depthPath.isEmpty())
    {
        return false;
    }

    cv::Mat depthImage;
    if (!RobotDepthPointCloudBuilder::loadDepthImage(depthPath, depthImage, errorMessage))
    {
        return false;
    }

    if (!result.annotatedBgr.empty())
    {
        const cv::Size rgbSize = result.annotatedBgr.size();
        if (depthImage.cols != rgbSize.width || depthImage.rows != rgbSize.height)
        {
            errorMessage = QStringLiteral("深度图尺寸 %1×%2 与 RGB %3×%4 不一致，无法逐像素对应")
                .arg(depthImage.cols)
                .arg(depthImage.rows)
                .arg(rgbSize.width)
                .arg(rgbSize.height);
            return false;
        }
    }

    const cv::Mat featureMask = RobotYoloDepthOverlay::buildFeatureMask(result, depthImage.size());
    const int stride = pointCloudStrideForImage(depthImage, pixelStride);

    RobotDepthPointCloudBuilder::Options options;
    options.depthScale = depthScale;
    options.pixelStride = stride;
    double resolvedScale = depthScale;
    options.resolvedDepthScale = &resolvedScale;

    if (!RobotDepthPointCloudBuilder::buildFromDepthAndMask(
            depthImage,
            featureMask,
            intrinsics,
            options,
            cloud,
            errorMessage))
    {
        return false;
    }
    if (resolvedDepthScale)
    {
        *resolvedDepthScale = resolvedScale;
    }

    blocks.reserve(result.detections.size());
    for (size_t index = 0; index < result.detections.size(); ++index)
    {
        const RobotYoloSegDetection& detection = result.detections[index];
        const cv::Mat detectionMask =
            RobotYoloDepthOverlay::buildDetectionMask(detection, depthImage.size());
        if (detectionMask.empty())
        {
            continue;
        }

        RobotDepthPointCloudBuilder::Options blockOptions = options;
        blockOptions.autoAdjustDepthUnit = false;
        blockOptions.depthScale = resolvedScale;
        blockOptions.resolvedDepthScale = nullptr;

        RobotColoredPointCloud blockCloud;
        QString blockError;
        if (!RobotDepthPointCloudBuilder::buildFeatureOnlyFromDepthAndMask(
                depthImage,
                detectionMask,
                intrinsics,
                blockOptions,
                blockCloud,
                blockError) ||
            blockCloud.empty())
        {
            continue;
        }

        RobotPointCloudFeatureBlock block;
        block.id = QUuid::createUuid().toString(QUuid::WithoutBraces);
        block.label = detection.className.isEmpty()
            ? QStringLiteral("特征块 %1").arg(static_cast<int>(index) + 1)
            : QStringLiteral("%1 #%2").arg(detection.className).arg(static_cast<int>(index) + 1);
        block.cloud = std::move(blockCloud);
        blocks.push_back(std::move(block));
    }
    return true;
}
}

bool RobotHandEyeModule::buildYoloCameraFrameCloud(
    const RobotYoloSegResult& result,
    const QString& depthPath,
    RobotColoredPointCloud& cloud,
    std::vector<RobotPointCloudFeatureBlock>& blocks,
    QString& errorMessage,
    int pixelStride)
{
    if (!yoloSegPanel_)
    {
        errorMessage = tr("YOLO 面板未就绪");
        return false;
    }

    const double requestedDepthScale = yoloSegPanel_->depthScale();
    const RobotCameraIntrinsics camera = yoloSegPanel_->currentCameraIntrinsics();
    const RobotPclIntrinsics intrinsics{camera.fx, camera.fy, camera.cx, camera.cy};
    double resolvedDepthScale = requestedDepthScale;
    const bool built = buildCameraCloudFromYolo(
        result,
        depthPath,
        intrinsics,
        requestedDepthScale,
        pixelStride,
        cloud,
        blocks,
        errorMessage,
        &resolvedDepthScale);
    if (built && std::abs(resolvedDepthScale - requestedDepthScale) > 1e-9)
    {
        yoloSegPanel_->applyUiSettings(yoloSegPanel_->currentCameraIntrinsics(), resolvedDepthScale);
        RV_LOG_INFO(
            tr("已自动校正深度缩放：%1 → %2（请确认与深度图单位一致）")
                .arg(requestedDepthScale, 0, 'g', 6)
                .arg(resolvedDepthScale, 0, 'g', 6));
    }
    return built;
}

void RobotHandEyeModule::buildAndEmitYoloPointCloud(const RobotYoloSegResult& result)
{
    if (!yoloSegPanel_)
    {
        return;
    }

    const QString depthPath = yoloSegPanel_->selectedDepthPath();
    RobotColoredPointCloud cloud;
    std::vector<RobotPointCloudFeatureBlock> blocks;
    QString cloudError;
    if (!buildYoloCameraFrameCloud(result, depthPath, cloud, blocks, cloudError))
    {
        if (!cloudError.isEmpty())
        {
            yoloSegPanel_->setStatusText(cloudError);
            updateStatus(cloudError);
            RV_LOG_ERROR(cloudError);
        }
        return;
    }

    const QString displayName = tr("YOLO 点云");
    const QString objectId = QUuid::createUuid().toString(QUuid::WithoutBraces);
    const auto model = robotCreatePointCloudModel(objectId, displayName, depthPath, cloud);
    if (!model)
    {
        yoloSegPanel_->setStatusText(tr("无法创建 YOLO 点云对象"));
        updateStatus(tr("无法创建 YOLO 点云对象"));
        RV_LOG_ERROR(tr("无法创建 YOLO 点云对象"));
        return;
    }

    model->setFeatureBlocks(std::move(blocks));

    Q_EMIT yoloPointCloudModelReady(model);

    float minX = std::numeric_limits<float>::max();
    float maxX = std::numeric_limits<float>::lowest();
    float minY = std::numeric_limits<float>::max();
    float maxY = std::numeric_limits<float>::lowest();
    float minZ = std::numeric_limits<float>::max();
    float maxZ = std::numeric_limits<float>::lowest();
    for (const auto& point : cloud.cloud)
    {
        minX = std::min(minX, point.x);
        maxX = std::max(maxX, point.x);
        minY = std::min(minY, point.y);
        maxY = std::max(maxY, point.y);
        minZ = std::min(minZ, point.z);
        maxZ = std::max(maxZ, point.z);
    }
    RV_LOG_INFO(
        tr("YOLO 点云范围 (m): X[%1,%2] Y[%3,%4] Z[%5,%6]，depthScale=%7")
            .arg(minX, 0, 'f', 3)
            .arg(maxX, 0, 'f', 3)
            .arg(minY, 0, 'f', 3)
            .arg(maxY, 0, 'f', 3)
            .arg(minZ, 0, 'f', 3)
            .arg(maxZ, 0, 'f', 3)
            .arg(yoloSegPanel_->depthScale(), 0, 'g', 6));

    yoloSegPanel_->setStatusText(
        tr("推理完成：%1 个目标，点云 %2 点（红=特征，绿=背景）")
            .arg(static_cast<int>(result.detections.size()))
            .arg(model->cloud().pointCount()));
    updateStatus(tr("YOLO 点云已生成: %1 点").arg(model->cloud().pointCount()));
    RV_LOG_INFO(tr("YOLO 点云已生成: %1 点").arg(model->cloud().pointCount()));
}

namespace
{
QString normalizedImagePath(const QString& path)
{
    return QFileInfo(path).absoluteFilePath().toLower();
}
}

void RobotHandEyeModule::loadYoloFolderPoseBindings(const QString& folderPath)
{
    QMap<QString, Pose6d> folderPoses;
    QString message;
    if (!RobotCalibrationDataLoader::loadFromFolder(folderPath, folderPoses, message))
    {
        return;
    }

    for (auto it = folderPoses.constBegin(); it != folderPoses.constEnd(); ++it)
    {
        imagePoseBindings_.insert(QFileInfo(it.key()).absoluteFilePath(), it.value());
    }
}

namespace
{
int imageIndexFromRgbPath(const QString& rgbPath)
{
    const QRegularExpression numberAtEnd(QStringLiteral("(\\d+)$"));
    const QRegularExpressionMatch match = numberAtEnd.match(QFileInfo(rgbPath).completeBaseName());
    if (!match.hasMatch())
    {
        return -1;
    }
    return match.captured(1).toInt();
}

QMap<int, Pose6d> parseFanucPoseFile(const QString& filePath, QString* errorMessage)
{
    QMap<int, Pose6d> poses;
    QFile file(filePath);
    if (!file.open(QIODevice::ReadOnly))
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("无法打开 FANUC 位姿文件: %1").arg(filePath);
        }
        return poses;
    }

    const QRegularExpression numberToken(QStringLiteral("[-+]?(?:\\d+\\.?\\d*|\\.\\d+)(?:[eE][-+]?\\d+)?"));
    int sequentialIndex = 1;
    while (!file.atEnd())
    {
        const QString line = QString::fromUtf8(file.readLine()).trimmed();
        if (line.isEmpty())
        {
            continue;
        }

        int poseIndex = sequentialIndex;
        QString body = line;
        const int ideographicComma = line.indexOf(QChar(0x3001));
        const int comma = line.indexOf(QLatin1Char(','));
        const int separator = ideographicComma >= 0 ? ideographicComma : comma;
        if (separator > 0)
        {
            bool indexOk = false;
            const int parsedIndex = line.left(separator).toInt(&indexOk);
            if (indexOk)
            {
                poseIndex = parsedIndex;
                body = line.mid(separator + 1);
            }
        }

        QVector<double> numbers;
        QRegularExpressionMatchIterator iterator = numberToken.globalMatch(body);
        while (iterator.hasNext())
        {
            numbers.push_back(iterator.next().captured().toDouble());
        }
        if (numbers.size() < 6)
        {
            continue;
        }

        Pose6d pose;
        pose.x = numbers[0];
        pose.y = numbers[1];
        pose.z = numbers[2];
        // FANUC：先绕 X 转 R，再绕 Y 转 P，再绕 Z 转 W。求解器的 ZYX 内旋用 rx=W、ry=P、rz=R。
        pose.rx = numbers[3];
        pose.ry = numbers[4];
        pose.rz = numbers[5];
        poses.insert(poseIndex, pose);
        sequentialIndex = poseIndex + 1;
    }

    if (poses.isEmpty() && errorMessage)
    {
        *errorMessage = QStringLiteral("FANUC 位姿文件没有有效的 X Y Z W P R 行: %1").arg(filePath);
    }
    return poses;
}
}

void RobotHandEyeModule::bindFanucPosesFromFolder(const QString& folderPath)
{
    const QString posePath = QDir(folderPath).filePath(QStringLiteral("机器人位姿.txt"));
    if (!QFileInfo::exists(posePath))
    {
        return;
    }

    QString errorMessage;
    const QMap<int, Pose6d> poses = parseFanucPoseFile(posePath, &errorMessage);
    if (poses.isEmpty())
    {
        if (!errorMessage.isEmpty())
        {
            RV_LOG_WARN(errorMessage);
        }
        return;
    }

    int boundCount = 0;
    for (const QString& rgbPath : yoloRgbPaths_)
    {
        const int imageIndex = imageIndexFromRgbPath(rgbPath);
        if (!poses.contains(imageIndex))
        {
            continue;
        }
        imagePoseBindings_.insert(QFileInfo(rgbPath).absoluteFilePath(), poses.value(imageIndex));
        ++boundCount;
    }
    RV_LOG_INFO(tr("已按 FANUC WPR 绑定 %1 张图像的末端位姿").arg(boundCount));
}

bool RobotHandEyeModule::loadFolderHandEyeCalibration(
    const QString& folderPath,
    RobotHandEyeCalibrationData& data,
    QString* errorMessage) const
{
    const QString calibrationPath = QDir(folderPath).filePath(QStringLiteral("calibration_result.json"));
    if (!QFileInfo::exists(calibrationPath))
    {
        return false;
    }
    return RobotHandEyeCoordAlign::loadFromFile(calibrationPath, data, errorMessage);
}

void RobotHandEyeModule::bindYoloFlangePose(const QString& rgbPath, const Pose6d& pose)
{
    const QString key = QFileInfo(rgbPath).absoluteFilePath();
    imagePoseBindings_.insert(key, pose);

    QString message;
    if (!RobotCalibrationDataLoader::saveGlobalBindings(imagePoseBindings_, message))
    {
        RV_LOG_WARN(tr("保存位姿绑定失败: %1").arg(message));
    }

    if (!yoloFolderPath_.isEmpty())
    {
        QMap<QString, Pose6d> folderBindings;
        QString loadMessage;
        RobotCalibrationDataLoader::loadFromFolder(yoloFolderPath_, folderBindings, loadMessage);
        folderBindings.insert(key, pose);
        QStringList folderPaths;
        for (auto it = folderBindings.constBegin(); it != folderBindings.constEnd(); ++it)
        {
            folderPaths.append(it.key());
        }
        if (!RobotCalibrationDataLoader::saveToFolder(
                yoloFolderPath_,
                folderPaths,
                folderBindings,
                message))
        {
            RV_LOG_WARN(tr("保存文件夹位姿失败: %1").arg(message));
        }
    }

    notifyDirty();
}

bool RobotHandEyeModule::findBoundFlangePose(const QString& rgbPath, Pose6d& pose) const
{
    const QString wanted = normalizedImagePath(rgbPath);
    for (auto it = imagePoseBindings_.constBegin(); it != imagePoseBindings_.constEnd(); ++it)
    {
        if (normalizedImagePath(it.key()) == wanted)
        {
            pose = it.value();
            return true;
        }
    }
    return false;
}

void RobotHandEyeModule::updateYoloPoseBindingSummary()
{
    if (!yoloSegPanel_)
    {
        return;
    }

    int boundCount = 0;
    for (const QString& rgbPath : yoloRgbPaths_)
    {
        Pose6d pose;
        if (findBoundFlangePose(rgbPath, pose))
        {
            ++boundCount;
        }
    }
    yoloSegPanel_->setPoseBindingSummary(boundCount, yoloRgbPaths_.size());
}

RobotYoloSegResult RobotHandEyeModule::activeYoloResultForRgb(const QString& rgbPath) const
{
    RobotYoloSegResult result = yoloResultCache_.value(rgbPath);
    const std::vector<RobotYoloSegDetection> allDetections =
        yoloAllDetectionsByRgb_.value(rgbPath, result.detections);
    const std::vector<bool> removedFlags = yoloDetectionFlagsByRgb_.value(rgbPath);

    result.detections.clear();
    result.detections.reserve(allDetections.size());
    for (size_t index = 0; index < allDetections.size(); ++index)
    {
        const bool removed = index < removedFlags.size() && removedFlags[index];
        if (!removed)
        {
            result.detections.push_back(allDetections[index]);
        }
    }
    return result;
}

void RobotHandEyeModule::onYoloRecordFlangePoseRequested()
{
    if (yoloImagePath_.isEmpty())
    {
        const QString message = tr("请先打开一张 RGB 图，再记录末端位姿");
        if (yoloSegPanel_)
        {
            yoloSegPanel_->setStatusText(message);
        }
        updateStatus(message);
        return;
    }

    Pose6d initialPose;
    findBoundFlangePose(yoloImagePath_, initialPose);
    RobotPoseInputDialog dialog(yoloImagePath_, initialPose, this);
    if (dialog.exec() != QDialog::Accepted)
    {
        return;
    }

    bindYoloFlangePose(yoloImagePath_, dialog.pose());
    updateYoloPoseBindingSummary();
    const QString message = tr("已记录末端位姿: %1").arg(QFileInfo(yoloImagePath_).fileName());
    if (yoloSegPanel_)
    {
        yoloSegPanel_->setStatusText(message);
    }
    updateStatus(message);
}

void RobotHandEyeModule::onYoloMergeWorkpieceCloudRequested()
{
    fuseYoloWorkpiecePointCloud();
}

void RobotHandEyeModule::fuseYoloWorkpiecePointCloud()
{
    if (!yoloSegPanel_ || !yoloSegPanel_->isMultiFolderMode())
    {
        return;
    }

    if (yoloRgbPaths_.isEmpty())
    {
        const QString message = tr("请先选择包含 RGB/深度图的文件夹");
        yoloSegPanel_->setStatusText(message);
        updateStatus(message);
        return;
    }

    RobotHandEyeCalibrationData calibration;
    QString calibrationError;
    if (!loadFolderHandEyeCalibration(yoloFolderPath_, calibration, &calibrationError)
        && !RobotHandEyeCoordAlign::loadLatest(calibration, &calibrationError))
    {
        const QString message = calibrationError.isEmpty()
            ? tr("未找到手眼标定结果")
            : calibrationError;
        yoloSegPanel_->setStatusText(message);
        updateStatus(message);
        RV_LOG_ERROR(message);
        return;
    }

    const RobotTransform3d flangeToWorkpiece = RobotTransform3d::identity();
    RobotTransform3d probe;
    Pose6d probePose;
    if (!RobotHandEyeCoordAlign::cameraToWorkpiece(
            calibration,
            probePose,
            flangeToWorkpiece,
            probe,
            &calibrationError))
    {
        yoloSegPanel_->setStatusText(calibrationError);
        updateStatus(calibrationError);
        RV_LOG_ERROR(calibrationError);
        return;
    }

    if (yoloFusionRunning_)
    {
        return;
    }

    const RobotCameraIntrinsics camera = yoloSegPanel_->currentCameraIntrinsics();
    const RobotPclIntrinsics intrinsics{camera.fx, camera.fy, camera.cx, camera.cy};
    const double depthScale = yoloSegPanel_->depthScale();
    const bool voxelEnabled = yoloSegPanel_->voxelDownsampleEnabled();
    const double voxelLeafSize = yoloSegPanel_->voxelLeafSizeMm();
    const QStringList rgbPaths = yoloRgbPaths_;
    const QMap<QString, QString> depthByRgb = yoloDepthByRgb_;
    const QMap<QString, RobotYoloSegResult> results = yoloResultCache_;
    const QMap<QString, Pose6d> poses = imagePoseBindings_;
    const QString folderPath = yoloFolderPath_;

    yoloFusionRunning_ = true;
    yoloSegPanel_->setBusy(true);
    yoloSegPanel_->setStatusText(tr("推理已完成，正在反投影并合并点云…"));

    struct FusionOutcome
    {
        RobotColoredPointCloud merged;
        std::vector<RobotPointCloudFeatureBlock> blocks;
        int usedCount = 0;
        int skippedPoseCount = 0;
        int failedCount = 0;
        int pendingCount = 0;
        QString error;
    };

    auto* watcher = new QFutureWatcher<FusionOutcome>(this);
    connect(watcher, &QFutureWatcher<FusionOutcome>::finished, this, [this, watcher, folderPath]() {
        yoloFusionRunning_ = false;
        FusionOutcome outcome;
        try
        {
            outcome = watcher->result();
        }
        catch (...)
        {
            outcome.error = tr("点云合并发生未知异常");
        }
        watcher->deleteLater();
        if (yoloSegPanel_)
        {
            yoloSegPanel_->setBusy(false);
        }
        if (!outcome.error.isEmpty())
        {
            if (yoloSegPanel_)
            {
                yoloSegPanel_->setStatusText(outcome.error);
            }
            updateStatus(outcome.error);
            RV_LOG_ERROR(outcome.error);
            return;
        }
        if (outcome.usedCount <= 0 || outcome.merged.empty())
        {
            const QString message = tr("没有可合并的视角：未推理 %1 张，缺末端位姿 %2 张，失败 %3 张")
                .arg(outcome.pendingCount)
                .arg(outcome.skippedPoseCount)
                .arg(outcome.failedCount);
            if (yoloSegPanel_)
            {
                yoloSegPanel_->setStatusText(message);
            }
            updateStatus(message);
            RV_LOG_WARN(message);
            return;
        }

        const QString objectId = QUuid::createUuid().toString(QUuid::WithoutBraces);
        const auto model = robotCreatePointCloudModel(
            objectId,
            tr("YOLO 末端工件点云"),
            folderPath,
            outcome.merged);
        if (!model)
        {
            const QString message = tr("无法创建工件点云对象");
            if (yoloSegPanel_)
            {
                yoloSegPanel_->setStatusText(message);
            }
            updateStatus(message);
            RV_LOG_ERROR(message);
            return;
        }

        model->setFeatureBlocks(std::move(outcome.blocks));
        Q_EMIT yoloPointCloudClearRequested();
        Q_EMIT yoloPointCloudModelReady(model);

        const QString message = tr("已将 %1 张点云变换到同一末端坐标系，共 %2 点（未推理 %3，缺位姿 %4，失败 %5）")
            .arg(outcome.usedCount)
            .arg(model->cloud().pointCount())
            .arg(outcome.pendingCount)
            .arg(outcome.skippedPoseCount)
            .arg(outcome.failedCount);
        if (yoloSegPanel_)
        {
            yoloSegPanel_->setStatusText(message);
        }
        updateStatus(message);
        RV_LOG_INFO(message);
    });

    watcher->setFuture(QtConcurrent::run([
        rgbPaths,
        depthByRgb,
        results,
        poses,
        calibration,
        flangeToWorkpiece,
        intrinsics,
        depthScale,
        voxelEnabled,
        voxelLeafSize]() {
        FusionOutcome outcome;
        for (int index = 0; index < rgbPaths.size(); ++index)
        {
            const QString rgbPath = rgbPaths.at(index);
            if (!results.contains(rgbPath))
            {
                ++outcome.pendingCount;
                continue;
            }
            const RobotYoloSegResult cached = results.value(rgbPath);
            if (!cached.success)
            {
                ++outcome.failedCount;
                continue;
            }

            const QString wanted = normalizedImagePath(rgbPath);
            bool hasPose = false;
            Pose6d flangePose;
            for (auto it = poses.constBegin(); it != poses.constEnd(); ++it)
            {
                if (normalizedImagePath(it.key()) == wanted)
                {
                    flangePose = it.value();
                    hasPose = true;
                    break;
                }
            }
            if (!hasPose)
            {
                ++outcome.skippedPoseCount;
                continue;
            }

            RobotColoredPointCloud cameraCloud;
            std::vector<RobotPointCloudFeatureBlock> blocks;
            QString cloudError;
            if (!buildCameraCloudFromYolo(
                    cached,
                    depthByRgb.value(rgbPath),
                    intrinsics,
                    depthScale,
                    0,
                    cameraCloud,
                    blocks,
                    cloudError,
                    nullptr))
            {
                ++outcome.failedCount;
                continue;
            }

            RobotTransform3d workpieceFromCamera;
            if (!RobotHandEyeCoordAlign::cameraToWorkpiece(
                    calibration,
                    flangePose,
                    flangeToWorkpiece,
                    workpieceFromCamera,
                    &cloudError))
            {
                outcome.error = cloudError;
                return outcome;
            }

            outcome.merged.append(RobotPointCloudRigidTransform::apply(cameraCloud, workpieceFromCamera));
            for (RobotPointCloudFeatureBlock& block : blocks)
            {
                block.cloud = RobotPointCloudRigidTransform::apply(block.cloud, workpieceFromCamera);
                block.label = QStringLiteral("视角%1 %2").arg(index + 1).arg(block.label);
                block.id = QUuid::createUuid().toString(QUuid::WithoutBraces);
                outcome.blocks.push_back(std::move(block));
            }
            ++outcome.usedCount;
        }

        if (voxelEnabled && !outcome.merged.empty())
        {
            RobotPointCloudFilterParams params;
            params.kind = RobotPointCloudFilterKind::VoxelGrid;
            params.voxelLeafSize = voxelLeafSize;
            const RobotPointCloudFilterResult filtered = RobotPointCloudFilter::apply(outcome.merged, params);
            if (filtered.success && !filtered.cloud.empty())
            {
                outcome.merged = filtered.cloud;
            }
        }
        return outcome;
    }));
}

void RobotHandEyeModule::syncYoloDetectionState()
{
    if (!yoloSegPanel_)
    {
        return;
    }

    yoloCurrentResult_.detections.clear();
    yoloCurrentResult_.detections.reserve(yoloAllDetections_.size());
    for (size_t index = 0; index < yoloAllDetections_.size(); ++index)
    {
        const bool removed = index < yoloDetectionRemovedFlags_.size() && yoloDetectionRemovedFlags_[index];
        if (!removed)
        {
            yoloCurrentResult_.detections.push_back(yoloAllDetections_[index]);
        }
    }

    if (!yoloSourceBgr_.empty())
    {
        RobotYoloSegEngine::renderAnnotatedImage(
            yoloSourceBgr_,
            yoloCurrentResult_.detections,
            yoloCurrentResult_.annotatedBgr);
        yoloAnnotatedImage_ = RobotYoloSegEngine::toQImage(yoloCurrentResult_.annotatedBgr);
    }

    const int activeCount = static_cast<int>(yoloCurrentResult_.detections.size());
    const int totalCount = static_cast<int>(yoloAllDetections_.size());
    yoloSegPanel_->updateDetectionSummary(activeCount, totalCount);
    yoloSegPanel_->setStatusText(
        tr("当前显示 %1 / %2 个特征，点云与预览已同步")
            .arg(activeCount)
            .arg(totalCount));

    if (!yoloCurrentResult_.detections.empty() || !yoloSegPanel_->selectedDepthPath().isEmpty())
    {
        buildYoloDepthSegPreview(yoloCurrentResult_);
        if (yoloSegPanel_->isMultiFolderMode())
        {
            fuseYoloWorkpiecePointCloud();
        }
        else
        {
            buildAndEmitYoloPointCloud(yoloCurrentResult_);
        }
    }

    if (previewMode_ == PreviewMode::YoloSeg)
    {
        updateImagePreview();
        updateYoloPreviewViewControls();
    }

    updateStatus(tr("YOLO 特征已更新: 显示 %1 / %2").arg(activeCount).arg(totalCount));
    RV_LOG_INFO(tr("YOLO 特征已更新: 显示 %1 / %2").arg(activeCount).arg(totalCount));

    if (!yoloImagePath_.isEmpty() && yoloSegPanel_ && yoloSegPanel_->isMultiFolderMode())
    {
        yoloAllDetectionsByRgb_.insert(yoloImagePath_, yoloAllDetections_);
        yoloDetectionFlagsByRgb_.insert(yoloImagePath_, yoloDetectionRemovedFlags_);
        if (yoloResultCache_.contains(yoloImagePath_))
        {
            RobotYoloSegResult cached = yoloResultCache_.value(yoloImagePath_);
            cached.detections = yoloCurrentResult_.detections;
            cached.annotatedBgr = yoloCurrentResult_.annotatedBgr;
            yoloResultCache_.insert(yoloImagePath_, cached);
        }
    }

    notifyDirty();
}

void RobotHandEyeModule::onYoloViewDetectionResults()
{
    if (!yoloSegPanel_)
    {
        return;
    }

    RobotYoloDetectionResultDialog dialog(this);
    dialog.setDetectionStates(yoloAllDetections_, yoloDetectionRemovedFlags_);
    connect(&dialog, &RobotYoloDetectionResultDialog::detectionsChanged, this, [this, &dialog]() {
        yoloAllDetections_ = dialog.allDetections();
        yoloDetectionRemovedFlags_ = dialog.removedFlags();
        syncYoloDetectionState();
    });
    dialog.exec();
}

void RobotHandEyeModule::setupImageCentralPage()
{
    imagePage_ = new QWidget;
    imagePage_->setFocusPolicy(Qt::StrongFocus);
    imagePage_->installEventFilter(this);
    auto* imagePageLayout = new QVBoxLayout(imagePage_);
    imagePageLayout->setContentsMargins(0, 0, 0, 0);

    auto* imageScroll = new QScrollArea;
    imageScroll_ = imageScroll;
    imageScroll->setWidgetResizable(true);
    imageScroll->setFrameShape(QFrame::NoFrame);
    imageScroll->setStyleSheet(
        QStringLiteral("background: %1; border: 1px solid %2; border-radius: 4px;")
            .arg(RobotAppTheme::colorsFor(RobotAppTheme::currentTheme()).inputBackground,
                 RobotAppTheme::colorsFor(RobotAppTheme::currentTheme()).border));
    imageScroll->setFocusPolicy(Qt::StrongFocus);
    imageLabel_ = new QLabel;
    imageLabel_->setAlignment(Qt::AlignCenter);
    imageLabel_->setMinimumSize(480, 360);
    imageLabel_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    imageLabel_->setStyleSheet(
        QStringLiteral("color: %1; background: %2;")
            .arg(RobotAppTheme::colorsFor(RobotAppTheme::currentTheme()).mutedText,
                 RobotAppTheme::colorsFor(RobotAppTheme::currentTheme()).inputBackground));
    imageLabel_->setText(tr("请加载标定板图像"));
    imageLabel_->installEventFilter(this);
    imageScroll->setWidget(imageLabel_);
    imageScrollViewport_ = imageScroll->viewport();
    imageScrollViewport_->installEventFilter(this);
    imageScrollViewport_->setMouseTracking(true);
    imagePageLayout->addWidget(imageScroll, 1);

    auto* imageNavLayout = new QHBoxLayout;
    prevImageButton_ = new QPushButton(tr("上一张 (A)"));
    nextImageButton_ = new QPushButton(tr("下一张 (D)"));
    yoloRgbViewButton_ = new QPushButton(tr("RGB 分割"));
    yoloDepthViewButton_ = new QPushButton(tr("深度映射"));
    yoloRgbViewButton_->setCheckable(true);
    yoloDepthViewButton_->setCheckable(true);
    yoloRgbViewButton_->setVisible(false);
    yoloDepthViewButton_->setVisible(false);
    yoloRgbViewButton_->setChecked(true);
    imageIndexLabel_ = new QLabel(tr("0 / 0"));
    imageIndexLabel_->setAlignment(Qt::AlignCenter);
    imageNavLayout->addWidget(prevImageButton_);
    imageNavLayout->addWidget(yoloRgbViewButton_);
    imageNavLayout->addWidget(yoloDepthViewButton_);
    imageNavLayout->addWidget(imageIndexLabel_, 1);
    imageNavLayout->addWidget(nextImageButton_);
    imagePageLayout->addLayout(imageNavLayout);

    connect(prevImageButton_, &QPushButton::clicked, this, &RobotHandEyeModule::showPreviousImage);
    connect(nextImageButton_, &QPushButton::clicked, this, &RobotHandEyeModule::showNextImage);
    connect(yoloRgbViewButton_, &QPushButton::clicked, this, [this]() {
        setYoloImageView(YoloImageView::RgbSegmentation);
    });
    connect(yoloDepthViewButton_, &QPushButton::clicked, this, [this]() {
        setYoloImageView(YoloImageView::DepthSegmentation);
    });

    updateYoloPreviewViewControls();

    auto* previousShortcut = new QShortcut(QKeySequence(Qt::Key_A), imagePage_);
    previousShortcut->setContext(Qt::WidgetWithChildrenShortcut);
    connect(previousShortcut, &QShortcut::activated, this, [this]() {
        if (isTextInputFocused())
        {
            return;
        }
        if (calibrationDockActive_)
        {
            showPreviousImage();
            return;
        }
        if (yoloDockActive_ && yoloSegPanel_ && yoloSegPanel_->isMultiFolderMode())
        {
            showPreviousImage();
        }
    });

    auto* nextShortcut = new QShortcut(QKeySequence(Qt::Key_D), imagePage_);
    nextShortcut->setContext(Qt::WidgetWithChildrenShortcut);
    connect(nextShortcut, &QShortcut::activated, this, [this]() {
        if (isTextInputFocused())
        {
            return;
        }
        if (calibrationDockActive_)
        {
            showNextImage();
            return;
        }
        if (yoloDockActive_ && yoloSegPanel_ && yoloSegPanel_->isMultiFolderMode())
        {
            showNextImage();
        }
    });

    updateImageNavigationControls();
    notifyImagePreviewAvailabilityChanged();
}

CalibrationType RobotHandEyeModule::currentCalibrationType() const
{
    return eyeInHandRadio_->isChecked() ? CalibrationType::EyeInHand : CalibrationType::EyeToHand;
}

BoardParams RobotHandEyeModule::currentBoardParams() const
{
    BoardParams board;
    board.cols = boardColsSpin_->value();
    board.rows = boardRowsSpin_->value();
    board.squareSizeMm = squareSizeSpin_->value();
    return board;
}

RobotCameraIntrinsics RobotHandEyeModule::currentCameraIntrinsics() const
{
    RobotCameraIntrinsics intrinsics;
    intrinsics.fx = fxSpin_->value();
    intrinsics.fy = fySpin_->value();
    intrinsics.cx = cxSpin_->value();
    intrinsics.cy = cySpin_->value();
    intrinsics.k1 = k1Spin_->value();
    intrinsics.k2 = k2Spin_->value();
    intrinsics.p1 = p1Spin_->value();
    intrinsics.p2 = p2Spin_->value();
    return intrinsics;
}

RobotEulerType RobotHandEyeModule::currentRobotEulerType() const
{
    if (!robotEulerTypeCombo_)
    {
        return RobotEulerType::FixedRxRyRz;
    }

    const int index = robotEulerTypeCombo_->currentIndex();
    if (index < 0)
    {
        return RobotEulerType::FixedRxRyRz;
    }

    return static_cast<RobotEulerType>(robotEulerTypeCombo_->itemData(index).toInt());
}

Pose6d RobotHandEyeModule::currentRobotPose() const
{
    Pose6d pose;
    pose.x = poseXSpin_->value();
    pose.y = poseYSpin_->value();
    pose.z = poseZSpin_->value();
    pose.rx = poseRxSpin_->value();
    pose.ry = poseRySpin_->value();
    pose.rz = poseRzSpin_->value();
    return pose;
}

void RobotHandEyeModule::setRobotPose(const Pose6d& pose)
{
    poseXSpin_->setValue(pose.x);
    poseYSpin_->setValue(pose.y);
    poseZSpin_->setValue(pose.z);
    poseRxSpin_->setValue(pose.rx);
    poseRySpin_->setValue(pose.ry);
    poseRzSpin_->setValue(pose.rz);
}

void RobotHandEyeModule::setRobotPoseDisplay(const Pose6d& pose)
{
    loadingPoseUi_ = true;
    setRobotPose(pose);
    loadingPoseUi_ = false;
}

void RobotHandEyeModule::setPoseSpinsEditable(bool editable)
{
    const auto spins = {
        poseXSpin_, poseYSpin_, poseZSpin_, poseRxSpin_, poseRySpin_, poseRzSpin_};
    for (auto* spin : spins)
    {
        if (spin)
        {
            spin->setReadOnly(!editable);
            spin->setButtonSymbols(editable ? QAbstractSpinBox::UpDownArrows : QAbstractSpinBox::NoButtons);
        }
    }
}

void RobotHandEyeModule::loadGlobalImagePoseBindings()
{
    QString message;
    QMap<QString, Pose6d> bindings;
    if (RobotCalibrationDataLoader::loadGlobalBindings(bindings, message))
    {
        for (auto it = bindings.constBegin(); it != bindings.constEnd(); ++it)
        {
            imagePoseBindings_.insert(it.key(), it.value());
        }
    }
}

void RobotHandEyeModule::persistCurrentImagePoseBindings()
{
    QString message;
    if (!currentImageFolderPath_.isEmpty())
    {
        if (!RobotCalibrationDataLoader::saveToFolder(
                currentImageFolderPath_,
                imagePaths_,
                imagePoseBindings_,
                message))
        {
            RV_LOG_WARN(tr("保存文件夹位姿绑定失败: %1").arg(message));
        }
        return;
    }

    if (!RobotCalibrationDataLoader::saveGlobalBindings(imagePoseBindings_, message))
    {
        RV_LOG_WARN(tr("保存位姿绑定失败: %1").arg(message));
    }
}

void RobotHandEyeModule::bindPoseToCurrentImage(const Pose6d& pose)
{
    if (currentImagePath_.isEmpty())
    {
        return;
    }

    imagePoseBindings_.insert(currentImagePath_, pose);
    updatePoseDeltaLabel();
    persistCurrentImagePoseBindings();
    refreshDataManagerState();
    notifyDirty();
}

bool RobotHandEyeModule::promptPoseForSingleImage(const QString& imagePath)
{
    Pose6d initialPose;
    if (imagePoseBindings_.contains(imagePath))
    {
        initialPose = imagePoseBindings_.value(imagePath);
    }

    RobotPoseInputDialog dialog(imagePath, initialPose, this);
    if (dialog.exec() != QDialog::Accepted)
    {
        return false;
    }

    bindPoseToCurrentImage(dialog.pose());
    updatePosePanelForCurrentImage();
    return true;
}

void RobotHandEyeModule::updatePosePanelForCurrentImage()
{
    if (!poseBindingInfoLabel_ || !editImagePoseButton_)
    {
        return;
    }

    if (currentImagePath_.isEmpty())
    {
        poseBindingInfoLabel_->setText(tr("当前图像: 未加载"));
        poseDeltaLabel_->setText(tr("相对上一张: --"));
        editImagePoseButton_->setEnabled(false);
        setRobotPoseDisplay({});
        return;
    }

    const QString fileName = QFileInfo(currentImagePath_).fileName();
    if (imagePoseBindings_.contains(currentImagePath_))
    {
        poseBindingInfoLabel_->setText(tr("当前图像: %1（已绑定位姿）").arg(fileName));
        setRobotPoseDisplay(imagePoseBindings_.value(currentImagePath_));
    }
    else
    {
        poseBindingInfoLabel_->setText(tr("当前图像: %1（未绑定位姿）").arg(fileName));
        setRobotPoseDisplay({});
    }

    updatePoseDeltaLabel();
    editImagePoseButton_->setEnabled(true);
    if (poseEditingEnabled_)
    {
        poseEditingEnabled_ = false;
        setPoseSpinsEditable(false);
        editImagePoseButton_->setText(tr("修改标定图像位姿"));
    }
}

void RobotHandEyeModule::updatePoseDeltaLabel()
{
    if (!poseDeltaLabel_)
    {
        return;
    }

    if (currentImageIndex_ <= 0 || currentImagePath_.isEmpty())
    {
        poseDeltaLabel_->setText(tr("相对上一张: --"));
        return;
    }

    const QString previousPath = imagePaths_.at(currentImageIndex_ - 1);
    if (!imagePoseBindings_.contains(currentImagePath_) || !imagePoseBindings_.contains(previousPath))
    {
        poseDeltaLabel_->setText(tr("相对上一张: 缺少位姿绑定"));
        return;
    }

    const Pose6d currentPose = imagePoseBindings_.value(currentImagePath_);
    const Pose6d previousPose = imagePoseBindings_.value(previousPath);
    poseDeltaLabel_->setText(
        tr("相对上一张 Δ: X=%1 Y=%2 Z=%3  Rx=%4 Ry=%5 Rz=%6")
            .arg(currentPose.x - previousPose.x, 0, 'f', 3)
            .arg(currentPose.y - previousPose.y, 0, 'f', 3)
            .arg(currentPose.z - previousPose.z, 0, 'f', 3)
            .arg(currentPose.rx - previousPose.rx, 0, 'f', 3)
            .arg(currentPose.ry - previousPose.ry, 0, 'f', 3)
            .arg(currentPose.rz - previousPose.rz, 0, 'f', 3));
}

void RobotHandEyeModule::onEditImagePose()
{
    if (currentImagePath_.isEmpty())
    {
        return;
    }

    if (!poseEditingEnabled_)
    {
        poseEditingEnabled_ = true;
        setPoseSpinsEditable(true);
        editImagePoseButton_->setText(tr("完成修改"));
        return;
    }

    poseEditingEnabled_ = false;
    setPoseSpinsEditable(false);
    editImagePoseButton_->setText(tr("修改标定图像位姿"));
    bindPoseToCurrentImage(currentRobotPose());
    updateStatus(tr("已更新图像位姿绑定: %1").arg(QFileInfo(currentImagePath_).fileName()));
}

void RobotHandEyeModule::onPoseBindingChanged()
{
    if (loadingPoseUi_ || !poseEditingEnabled_ || currentImagePath_.isEmpty())
    {
        return;
    }

    bindPoseToCurrentImage(currentRobotPose());
}

void RobotHandEyeModule::onCalibrationTypeChanged()
{
    session_.setCalibrationType(currentCalibrationType());
    updateTypeDescription();
    updateStatus(tr("已切换标定类型: %1").arg(calibrationTypeToString(currentCalibrationType())));
    if (!loadingSettings_)
    {
        notifyDirty();
    }
}

void RobotHandEyeModule::updateTypeDescription()
{
    if (eyeInHandRadio_->isChecked())
    {
        typeDescriptionLabel_->setText(
            tr("相机安装在机器人末端。求解相机坐标系到末端法兰坐标系的变换矩阵。参考算法至少需要 5 组样本。"));
    }
    else
    {
        typeDescriptionLabel_->setText(
            tr("相机固定在外部。求解相机坐标系到机器人基坐标系的变换矩阵。参考算法至少需要 5 组样本。"));
    }
}

void RobotHandEyeModule::updateStatus(const QString& message)
{
    RV_LOG_INFO(message);
    if (auto* mainWindow = qobject_cast<QMainWindow*>(window()))
    {
        mainWindow->statusBar()->showMessage(message, 5000);
    }
}

void RobotHandEyeModule::resetImageZoom()
{
    imageZoomFactor_ = 1.0;
}

void RobotHandEyeModule::setYoloImageView(YoloImageView view)
{
    if (view == YoloImageView::DepthSegmentation && yoloDepthSegImage_.isNull())
    {
        return;
    }

    yoloImageView_ = view;
    updateYoloPreviewViewControls();
    resetImageZoom();
    updateImagePreview();
}

void RobotHandEyeModule::updateYoloPreviewViewControls()
{
    const bool yoloMode = previewMode_ == PreviewMode::YoloSeg;
    if (yoloRgbViewButton_)
    {
        yoloRgbViewButton_->setVisible(yoloMode);
        yoloRgbViewButton_->setChecked(yoloImageView_ == YoloImageView::RgbSegmentation);
    }
    if (yoloDepthViewButton_)
    {
        yoloDepthViewButton_->setVisible(yoloMode);
        yoloDepthViewButton_->setEnabled(!yoloDepthSegImage_.isNull());
        yoloDepthViewButton_->setChecked(yoloImageView_ == YoloImageView::DepthSegmentation);
    }
}

void RobotHandEyeModule::notifyImagePreviewAvailabilityChanged()
{
    const bool available = isImagePreviewAvailable();
    if (imagePreviewAvailable_ == available)
    {
        return;
    }

    imagePreviewAvailable_ = available;
    Q_EMIT imagePreviewAvailableChanged(available);
}

void RobotHandEyeModule::updateImagePreview()
{
    if (!imageLabel_ || !imageScroll_)
    {
        return;
    }

    QImage previewImage;
    if (previewMode_ == PreviewMode::YoloSeg)
    {
        if (yoloImageView_ == YoloImageView::DepthSegmentation && !yoloDepthSegImage_.isNull())
        {
            previewImage = yoloDepthSegImage_;
        }
        else
        {
            previewImage = yoloAnnotatedImage_.isNull() ? yoloSourceImage_ : yoloAnnotatedImage_;
        }
        if (previewImage.isNull())
        {
            imageLabel_->clear();
            imageLabel_->setText(tr("请在 YOLO 分割面板选择图片"));
            imageScroll_->setWidgetResizable(true);
            notifyImagePreviewAvailabilityChanged();
            return;
        }
    }
    else if (previewMode_ == PreviewMode::DepthAlign)
    {
        previewImage = alignPreviewImage_;
        if (previewImage.isNull())
        {
            imageLabel_->clear();
            imageLabel_->setText(tr("请在深度图对齐面板加载姿态组"));
            imageScroll_->setWidgetResizable(true);
            notifyImagePreviewAvailabilityChanged();
            return;
        }
    }
    else if (currentDisplayImage_.isNull())
    {
        resetImageZoom();
        imagePaths_.clear();
        currentImageIndex_ = -1;
        imageLabel_->clear();
        imageLabel_->setText(tr("请加载标定板图像"));
        imageScroll_->setWidgetResizable(true);
        updateImageNavigationControls();
        updatePosePanelForCurrentImage();
        notifyImagePreviewAvailabilityChanged();
        return;
    }
    else
    {
        previewImage = currentDisplayImage_;
    }

    imageLabel_->setText(QString());
    const QSize viewportSize = imageScroll_->viewport()->size();
    QSize fitSize = previewImage.size();
    if (viewportSize.isValid() && !viewportSize.isEmpty())
    {
        fitSize.scale(viewportSize, Qt::KeepAspectRatio);
    }

    const int displayWidth = qMax(1, static_cast<int>(fitSize.width() * imageZoomFactor_));
    const int displayHeight = qMax(1, static_cast<int>(fitSize.height() * imageZoomFactor_));

    imageLabel_->setPixmap(QPixmap::fromImage(previewImage).scaled(
        displayWidth,
        displayHeight,
        Qt::KeepAspectRatio,
        Qt::SmoothTransformation));
    imageLabel_->setFixedSize(displayWidth, displayHeight);
    imageScroll_->setWidgetResizable(false);
    notifyImagePreviewAvailabilityChanged();
}

void RobotHandEyeModule::persistSamples()
{
    QString message;
    if (!RobotCalibrationSampleStore::save(session_.calibrationType(), session_.samples(), message))
    {
        RV_LOG_WARN(tr("样本保存失败: %1").arg(message));
    }
}

void RobotHandEyeModule::loadPersistedSamples()
{
    CalibrationType type = session_.calibrationType();
    std::vector<RobotCalibrationSample> samples;
    QString message;
    if (!RobotCalibrationSampleStore::load(type, samples, message))
    {
        return;
    }

    applyImportedSamples(type, samples);
    RV_LOG_INFO(tr("已加载 %1 组样本: %2").arg(samples.size()).arg(message));
}

void RobotHandEyeModule::applyImportedSamples(
    CalibrationType type,
    const std::vector<RobotCalibrationSample>& samples)
{
    session_.setCalibrationType(type);
    session_.setSamples(samples);

    if (type == CalibrationType::EyeInHand)
    {
        eyeInHandRadio_->setChecked(true);
    }
    else
    {
        eyeToHandRadio_->setChecked(true);
    }

    onCalibrationTypeChanged();
    refreshDataManagerState();
}

void RobotHandEyeModule::syncUiFromSession()
{
    const auto board = session_.boardParams();
    boardColsSpin_->setValue(board.cols);
    boardRowsSpin_->setValue(board.rows);
    squareSizeSpin_->setValue(board.squareSizeMm);

    const auto intrinsics = session_.cameraIntrinsics();
    fxSpin_->setValue(intrinsics.fx);
    fySpin_->setValue(intrinsics.fy);
    cxSpin_->setValue(intrinsics.cx);
    cySpin_->setValue(intrinsics.cy);
    k1Spin_->setValue(intrinsics.k1);
    k2Spin_->setValue(intrinsics.k2);
    p1Spin_->setValue(intrinsics.p1);
    p2Spin_->setValue(intrinsics.p2);

    if (robotEulerTypeCombo_)
    {
        const int target = static_cast<int>(session_.robotEulerType());
        for (int i = 0; i < robotEulerTypeCombo_->count(); ++i)
        {
            if (robotEulerTypeCombo_->itemData(i).toInt() == target)
            {
                robotEulerTypeCombo_->setCurrentIndex(i);
                break;
            }
        }
    }

    if (session_.calibrationType() == CalibrationType::EyeInHand)
    {
        eyeInHandRadio_->setChecked(true);
    }
    else
    {
        eyeToHandRadio_->setChecked(true);
    }

    updateTypeDescription();
}

void RobotHandEyeModule::onLoadImageMenu()
{
    QMenu menu(this);
    QAction* singleImageAction = menu.addAction(tr("单张图像..."));
    QAction* folderAction = menu.addAction(tr("图像文件夹..."));
    QAction* selectedAction = menu.exec(QCursor::pos());
    if (selectedAction == singleImageAction)
    {
        onLoadSingleImage();
    }
    else if (selectedAction == folderAction)
    {
        onLoadImageFolder();
    }
}

void RobotHandEyeModule::onLoadSingleImage()
{
    const QString filePath = QFileDialog::getOpenFileName(
        this, tr("加载标定图像"), QString(),
        tr("图像文件 (*.png *.jpg *.jpeg *.bmp *.tif *.tiff);;所有文件 (*.*)"));

    if (filePath.isEmpty())
    {
        return;
    }

    currentImageFolderPath_.clear();
    loadImagePathList({filePath}, 0);
    if (!imagePoseBindings_.contains(filePath))
    {
        promptPoseForSingleImage(filePath);
    }
    else
    {
        updatePosePanelForCurrentImage();
    }
    updateStatus(tr("已加载图像: %1").arg(filePath));
    saveSettings();
}

void RobotHandEyeModule::onLoadImageFolder()
{
    const QString folderPath = QFileDialog::getExistingDirectory(
        this, tr("加载图像文件夹"), QString(), QFileDialog::ShowDirsOnly);
    if (folderPath.isEmpty())
    {
        return;
    }

    const QStringList imageFiles = collectImagesFromDirectory(folderPath);
    if (imageFiles.isEmpty())
    {
        QMessageBox::warning(this, tr("加载失败"), tr("文件夹中未找到支持的图像文件:\n%1").arg(folderPath));
        return;
    }

    currentImageFolderPath_ = folderPath;
    QMap<QString, Pose6d> folderBindings;
    QString poseMessage;
    if (RobotCalibrationDataLoader::loadFromFolder(folderPath, folderBindings, poseMessage))
    {
        for (auto it = folderBindings.constBegin(); it != folderBindings.constEnd(); ++it)
        {
            imagePoseBindings_.insert(it.key(), it.value());
        }
        RV_LOG_INFO(poseMessage);
    }
    else
    {
        RV_LOG_WARN(tr("未加载文件夹位姿绑定: %1").arg(poseMessage));
    }

    loadImagePathList(imageFiles, 0);
    updateStatus(tr("已加载 %1 张图像: %2").arg(imageFiles.size()).arg(folderPath));
    saveSettings();
}

QStringList RobotHandEyeModule::collectImagesFromDirectory(const QString& directoryPath) const
{
    QDir directory(directoryPath);
    const QStringList nameFilters = {
        QStringLiteral("*.png"),
        QStringLiteral("*.jpg"),
        QStringLiteral("*.jpeg"),
        QStringLiteral("*.bmp"),
        QStringLiteral("*.tif"),
        QStringLiteral("*.tiff")
    };

    QStringList files = directory.entryList(nameFilters, QDir::Files, QDir::Name);
    files.removeDuplicates();
    std::sort(files.begin(), files.end(), [](const QString& left, const QString& right) {
        return left.localeAwareCompare(right) < 0;
    });

    QStringList absolutePaths;
    absolutePaths.reserve(files.size());
    for (const QString& fileName : files)
    {
        absolutePaths.push_back(directory.absoluteFilePath(fileName));
    }
    return absolutePaths;
}

void RobotHandEyeModule::loadImagePathList(const QStringList& paths, int startIndex)
{
    if (paths.isEmpty())
    {
        return;
    }

    imagePaths_ = paths;
    const int index = qBound(0, startIndex, paths.size() - 1);
    if (!loadImageAtIndex(index))
    {
        imagePaths_.clear();
        currentImageIndex_ = -1;
        updateImageNavigationControls();
    }

    refreshDataManagerState();
}

bool RobotHandEyeModule::loadImageAtIndex(int index)
{
    if (index < 0 || index >= imagePaths_.size())
    {
        return false;
    }

    const QString filePath = imagePaths_.at(index);
    QImage image(filePath);
    if (image.isNull())
    {
        QMessageBox::warning(this, tr("加载失败"), tr("无法读取图像:\n%1").arg(filePath));
        return false;
    }

    currentImageIndex_ = index;
    currentImagePath_ = filePath;
    previewMode_ = PreviewMode::Calibration;
    cornersDetected_ = false;
    currentCorners_.clear();
    currentAnnotatedImage_ = QImage();
    resetImageZoom();
    currentDisplayImage_ = image;
    cornerStatusLabel_->setText(tr("角点状态: 未检测"));
    cornerStatusLabel_->setStyleSheet(
        QStringLiteral("color: %1; background: transparent;")
            .arg(RobotAppTheme::colorsFor(RobotAppTheme::currentTheme()).mutedText));

    updateImagePreview();
    updateImageNavigationControls();
    updateYoloPreviewViewControls();
    updatePosePanelForCurrentImage();

    if (imagePage_)
    {
        imagePage_->setFocus();
    }
    refreshDataManagerState();
    return true;
}

void RobotHandEyeModule::showPreviousImage()
{
    if (depthAlignDockActive_)
    {
        const int index = depthAlignSession_.currentIndex();
        if (index > 0)
        {
            prepareAndShowDepthAlignPose(index - 1);
        }
        return;
    }

    if (calibrationDockActive_)
    {
        if (imagePaths_.size() <= 1 || currentImageIndex_ <= 0)
        {
            return;
        }

        if (loadImageAtIndex(currentImageIndex_ - 1))
        {
            updateStatus(tr("当前图像: %1 / %2 - %3")
                             .arg(currentImageIndex_ + 1)
                             .arg(imagePaths_.size())
                             .arg(QFileInfo(currentImagePath_).fileName()));
        }
        return;
    }

    if (yoloDockActive_ && yoloSegPanel_ && yoloSegPanel_->isMultiFolderMode())
    {
        if (yoloRgbPaths_.size() <= 1 || yoloCurrentRgbIndex_ <= 0)
        {
            return;
        }

        Q_EMIT yoloPointCloudClearRequested();
        loadYoloImageAtIndex(yoloCurrentRgbIndex_ - 1);
    }
}

void RobotHandEyeModule::showNextImage()
{
    if (depthAlignDockActive_)
    {
        const int index = depthAlignSession_.currentIndex();
        if (index >= 0 && index + 1 < static_cast<int>(depthAlignSession_.poses().size()))
        {
            prepareAndShowDepthAlignPose(index + 1);
        }
        return;
    }

    if (calibrationDockActive_)
    {
        if (imagePaths_.size() <= 1 || currentImageIndex_ < 0 || currentImageIndex_ >= imagePaths_.size() - 1)
        {
            return;
        }

        if (loadImageAtIndex(currentImageIndex_ + 1))
        {
            updateStatus(tr("当前图像: %1 / %2 - %3")
                             .arg(currentImageIndex_ + 1)
                             .arg(imagePaths_.size())
                             .arg(QFileInfo(currentImagePath_).fileName()));
        }
        return;
    }

    if (yoloDockActive_ && yoloSegPanel_ && yoloSegPanel_->isMultiFolderMode())
    {
        if (yoloRgbPaths_.size() <= 1 || yoloCurrentRgbIndex_ < 0
            || yoloCurrentRgbIndex_ >= yoloRgbPaths_.size() - 1)
        {
            return;
        }

        Q_EMIT yoloPointCloudClearRequested();
        loadYoloImageAtIndex(yoloCurrentRgbIndex_ + 1);
    }
}

void RobotHandEyeModule::setCalibrationDockActive(bool active)
{
    if (calibrationDockActive_ == active)
    {
        return;
    }

    calibrationDockActive_ = active;
    if (active)
    {
        yoloDockActive_ = false;
        depthAlignDockActive_ = false;
        previewMode_ = PreviewMode::Calibration;
        updateImagePreview();
    }
    updateImageNavigationControls();
}

void RobotHandEyeModule::setYoloDockActive(bool active)
{
    if (yoloDockActive_ == active)
    {
        return;
    }

    yoloDockActive_ = active;
    if (active)
    {
        calibrationDockActive_ = false;
        depthAlignDockActive_ = false;
        previewMode_ = PreviewMode::YoloSeg;
        updateImagePreview();
    }
    updateImageNavigationControls();
}

void RobotHandEyeModule::setDepthAlignDockActive(bool active)
{
    if (depthAlignDockActive_ == active)
    {
        return;
    }

    depthAlignDockActive_ = active;
    if (active)
    {
        calibrationDockActive_ = false;
        yoloDockActive_ = false;
        previewMode_ = PreviewMode::DepthAlign;
        applyDepthAlignParametersFromPanel();
        if (depthAlignSession_.currentIndex() >= 0)
        {
            prepareAndShowDepthAlignPose(depthAlignSession_.currentIndex());
        }
        else
        {
            updateImagePreview();
        }
    }
    updateImageNavigationControls();
}

void RobotHandEyeModule::updateImageNavigationControls()
{
    int total = 0;
    int current = 0;
    bool showFolderNav = false;
    bool canGoPrev = false;
    bool canGoNext = false;

    if (calibrationDockActive_)
    {
        total = imagePaths_.size();
        current = currentImageIndex_ >= 0 ? currentImageIndex_ + 1 : 0;
        showFolderNav = true;
        canGoPrev = total > 1 && currentImageIndex_ > 0;
        canGoNext = total > 1 && currentImageIndex_ >= 0 && currentImageIndex_ < total - 1;
    }
    else if (yoloDockActive_ && yoloSegPanel_ && yoloSegPanel_->isMultiFolderMode())
    {
        total = yoloRgbPaths_.size();
        current = yoloCurrentRgbIndex_ >= 0 ? yoloCurrentRgbIndex_ + 1 : 0;
        showFolderNav = total > 0;
        canGoPrev = total > 1 && yoloCurrentRgbIndex_ > 0;
        canGoNext = total > 1 && yoloCurrentRgbIndex_ >= 0 && yoloCurrentRgbIndex_ < total - 1;
    }
    else if (depthAlignDockActive_)
    {
        total = static_cast<int>(depthAlignSession_.poses().size());
        current = depthAlignSession_.currentIndex() >= 0 ? depthAlignSession_.currentIndex() + 1 : 0;
        showFolderNav = total > 0;
        canGoPrev = total > 1 && depthAlignSession_.currentIndex() > 0;
        canGoNext = total > 1 && depthAlignSession_.currentIndex() >= 0
            && depthAlignSession_.currentIndex() < total - 1;
    }

    if (imageIndexLabel_)
    {
        imageIndexLabel_->setVisible(showFolderNav);
        imageIndexLabel_->setText(tr("%1 / %2").arg(current).arg(total));
    }
    if (prevImageButton_)
    {
        prevImageButton_->setVisible(showFolderNav);
        prevImageButton_->setEnabled(showFolderNav && canGoPrev);
    }
    if (nextImageButton_)
    {
        nextImageButton_->setVisible(showFolderNav);
        nextImageButton_->setEnabled(showFolderNav && canGoNext);
    }
}

bool RobotHandEyeModule::isTextInputFocused() const
{
    const QWidget* focusWidget = QApplication::focusWidget();
    if (!focusWidget)
    {
        return false;
    }

    return qobject_cast<const QLineEdit*>(focusWidget)
        || qobject_cast<const QAbstractSpinBox*>(focusWidget)
        || qobject_cast<const QPlainTextEdit*>(focusWidget)
        || qobject_cast<const QTableWidget*>(focusWidget);
}

void RobotHandEyeModule::onDetectCorners()
{
    if (currentImagePath_.isEmpty())
    {
        QMessageBox::information(this, tr("提示"), tr("请先加载标定图像。"));
        return;
    }

    session_.setBoardParams(currentBoardParams());
    session_.setCameraIntrinsics(currentCameraIntrinsics());

    QString message;
    if (!session_.detectCornersForImage(currentImagePath_, currentDisplayImage_, currentCorners_, currentAnnotatedImage_, message))
    {
        RV_LOG_WARN(message);
        QMessageBox::warning(this, tr("角点检测失败"), message);
        return;
    }

    previewMode_ = PreviewMode::Calibration;

    cornersDetected_ = true;
    cornerStatusLabel_->setText(tr("角点状态: %1").arg(message));
    cornerStatusLabel_->setStyleSheet(
        QStringLiteral("color: %1; background: transparent; font-weight: bold;")
            .arg(RobotAppTheme::colorsFor(RobotAppTheme::currentTheme()).accent));
    currentDisplayImage_ = currentAnnotatedImage_;
    updateImagePreview();
    updateStatus(message);
}

void RobotHandEyeModule::onAddSample()
{
    if (currentImagePath_.isEmpty())
    {
        QMessageBox::information(this, tr("提示"), tr("请先加载标定图像。"));
        return;
    }
    if (!cornersDetected_)
    {
        QMessageBox::information(this, tr("提示"), tr("请先完成棋盘格角点检测。"));
        return;
    }
    if (!imagePoseBindings_.contains(currentImagePath_))
    {
        QMessageBox::information(this, tr("提示"), tr("当前图像尚未绑定位姿，请先输入或修改位姿。"));
        return;
    }

    session_.setCalibrationType(currentCalibrationType());
    session_.setBoardParams(currentBoardParams());
    session_.setCameraIntrinsics(currentCameraIntrinsics());

    QString message;
    if (!session_.addSample(currentImagePath_, imagePoseBindings_.value(currentImagePath_), message))
    {
        RV_LOG_WARN(message);
        QMessageBox::warning(this, tr("添加失败"), message);
        return;
    }

    persistSamples();
    updateStatus(message);
    refreshDataManagerState();
    notifyDirty();
}

void RobotHandEyeModule::onShowSampleList()
{
    RobotCalibrationSampleListDialog dialog(&session_, this);
    dialog.exec();
    if (dialog.samplesChanged())
    {
        persistSamples();
        updateStatus(tr("样本列表已更新，共 %1 组").arg(session_.samples().size()));
        notifyDirty();
    }
}

void RobotHandEyeModule::onStartCalibration()
{
    session_.setCalibrationType(currentCalibrationType());
    session_.setBoardParams(currentBoardParams());
    session_.setCameraIntrinsics(currentCameraIntrinsics());
    session_.setRobotEulerType(currentRobotEulerType());

    QString message;
    if (!session_.runCalibration(message))
    {
        const auto& result = session_.lastResult();
        logCalibrationTrace(result, false);
        RV_LOG_ERROR(tr("========== 标定失败 =========="));
        RV_LOG_ERROR(message);
        QMessageBox::warning(this, tr("标定失败"), message);
        return;
    }

    const auto& result = session_.lastResult();
    const RobotTransform3d& transform = session_.resultTransform();

    logCalibrationTrace(result, true);
    RV_LOG_INFO(tr("========== 手眼标定结果 =========="));
    RV_LOG_INFO(tr("标定类型: %1").arg(calibrationTypeToString(session_.calibrationType())));
    RV_LOG_INFO(tr("欧拉角类型: %1").arg(robotEulerTypeDisplayName(currentRobotEulerType())));
    RV_LOG_INFO(tr("有效样本数: %1").arg(session_.samples().size()));
    RV_LOG_INFO(message);
    RV_LOG_INFO(tr("平均样本残差: %1 mm").arg(result.meanSampleErrorMm, 0, 'f', 4));
    RV_LOG_INFO(tr("最大样本残差: %1 mm").arg(result.maxSampleErrorMm, 0, 'f', 4));
    RV_LOG_INFO(tr("变换矩阵 (4x4):"));
    RV_LOG_INFO(transform.toString());

    if (!result.sampleErrors.empty())
    {
        QString sampleErrorText = tr("各样本误差 (mm):");
        for (size_t i = 0; i < result.sampleErrors.size(); ++i)
        {
            sampleErrorText += QStringLiteral(" [%1]=%2").arg(i + 1).arg(result.sampleErrors[i], 0, 'f', 4);
        }
        RV_LOG_INFO(sampleErrorText);
    }

    QString savedPath;
    const bool saved = RobotCalibrationResultStore::saveLatest(
        session_.calibrationType(),
        transform,
        result,
        static_cast<int>(session_.samples().size()),
        savedPath);
    if (saved)
    {
        RV_LOG_INFO(tr("标定结果已保存: %1").arg(savedPath));
    }
    else
    {
        RV_LOG_WARN(tr("标定结果 JSON 保存失败: %1").arg(savedPath));
    }

    persistSamples();
    if (saved)
    {
        QMessageBox::information(
            this,
            tr("标定完成"),
            tr("%1\n\n详细结果见运行日志，已保存至:\n%2").arg(message).arg(savedPath));
    }
    else
    {
        QMessageBox::information(
            this,
            tr("标定完成"),
            tr("%1\n\n详细结果见运行日志。").arg(message));
    }
    updateStatus(message);
    notifyDirty();
}

RobotCalibrationUiSettings RobotHandEyeModule::collectSettingsFromUi() const
{
    RobotCalibrationUiSettings settings;
    settings.calibrationType = currentCalibrationType();
    settings.board = currentBoardParams();
    settings.intrinsics = currentCameraIntrinsics();
    settings.robotEulerType = currentRobotEulerType();
    settings.lastImagePath = currentImagePath_;
    return settings;
}

void RobotHandEyeModule::applySettingsToUi(const RobotCalibrationUiSettings& settings)
{
    loadingSettings_ = true;

    if (settings.calibrationType == CalibrationType::EyeInHand)
    {
        eyeInHandRadio_->setChecked(true);
    }
    else
    {
        eyeToHandRadio_->setChecked(true);
    }

    boardColsSpin_->setValue(settings.board.cols);
    boardRowsSpin_->setValue(settings.board.rows);
    squareSizeSpin_->setValue(settings.board.squareSizeMm);

    fxSpin_->setValue(settings.intrinsics.fx);
    fySpin_->setValue(settings.intrinsics.fy);
    cxSpin_->setValue(settings.intrinsics.cx);
    cySpin_->setValue(settings.intrinsics.cy);
    k1Spin_->setValue(settings.intrinsics.k1);
    k2Spin_->setValue(settings.intrinsics.k2);
    p1Spin_->setValue(settings.intrinsics.p1);
    p2Spin_->setValue(settings.intrinsics.p2);

    if (robotEulerTypeCombo_)
    {
        const int target = static_cast<int>(settings.robotEulerType);
        for (int i = 0; i < robotEulerTypeCombo_->count(); ++i)
        {
            if (robotEulerTypeCombo_->itemData(i).toInt() == target)
            {
                robotEulerTypeCombo_->setCurrentIndex(i);
                break;
            }
        }
    }

    loadingSettings_ = false;
}

void RobotHandEyeModule::restoreLastImage(const QString& filePath)
{
    if (filePath.isEmpty() || !QFile::exists(filePath))
    {
        return;
    }

    const QFileInfo fileInfo(filePath);
    const QStringList folderImages = collectImagesFromDirectory(fileInfo.absolutePath());
    const QString absolutePath = fileInfo.absoluteFilePath();
    const int index = folderImages.indexOf(absolutePath);
    if (folderImages.size() > 1 && index >= 0)
    {
        currentImageFolderPath_ = fileInfo.absolutePath();
        QMap<QString, Pose6d> folderBindings;
        QString poseMessage;
        if (RobotCalibrationDataLoader::loadFromFolder(currentImageFolderPath_, folderBindings, poseMessage))
        {
            for (auto it = folderBindings.constBegin(); it != folderBindings.constEnd(); ++it)
            {
                imagePoseBindings_.insert(it.key(), it.value());
            }
        }
        loadImagePathList(folderImages, index);
        return;
    }

    currentImageFolderPath_.clear();
    loadImagePathList({absolutePath}, 0);
}

void RobotHandEyeModule::loadSettings()
{
    RobotCalibrationUiSettings settings;
    if (!RobotCalibrationSettingsStore::load(settings))
    {
        return;
    }

    applySettingsToUi(settings);
    session_.setRobotEulerType(settings.robotEulerType);
    onCalibrationTypeChanged();
    restoreLastImage(settings.lastImagePath);
    refreshDataManagerState();
}

void RobotHandEyeModule::saveSettings()
{
    saveModuleSettings();
}

void RobotHandEyeModule::saveModuleSettings()
{
    RobotCalibrationSettingsStore::save(collectSettingsFromUi());
    applyDepthAlignParametersFromPanel();
    QString alignMessage;
    depthAlignSession_.saveSettings(alignMessage);
}

void RobotHandEyeModule::onDockActivated(const QString& dockId, bool active)
{
    if (dockId == QStringLiteral("handeye.calibration"))
    {
        setCalibrationDockActive(active);
    }
    else if (dockId == QStringLiteral("handeye.yolo"))
    {
        setYoloDockActive(active);
    }
    else if (dockId == QStringLiteral("handeye.depthAlign"))
    {
        setDepthAlignDockActive(active);
    }
}

void RobotHandEyeModule::onDockDeactivated(const QString& dockId)
{
    onDockActivated(dockId, false);
}

void RobotHandEyeModule::applyThemeToModule()
{
    const RobotAppTheme::ThemeColors colors = RobotAppTheme::colorsFor(RobotAppTheme::currentTheme());

    if (imagePage_)
    {
        QPalette pagePalette = imagePage_->palette();
        pagePalette.setColor(QPalette::Window, QColor(colors.surface));
        imagePage_->setAutoFillBackground(true);
        imagePage_->setPalette(pagePalette);
    }
    if (imageScroll_)
    {
        imageScroll_->setStyleSheet(
            QStringLiteral("background: %1; border: 1px solid %2; border-radius: 4px;")
                .arg(colors.inputBackground, colors.border));
    }
    if (imageScrollViewport_)
    {
        QPalette viewportPalette = imageScrollViewport_->palette();
        viewportPalette.setColor(QPalette::Window, QColor(colors.inputBackground));
        imageScrollViewport_->setAutoFillBackground(true);
        imageScrollViewport_->setPalette(viewportPalette);
    }
    if (imageLabel_)
    {
        imageLabel_->setStyleSheet(
            QStringLiteral("color: %1; background: %2;")
                .arg(colors.mutedText, colors.inputBackground));
    }
    if (imageIndexLabel_)
    {
        imageIndexLabel_->setStyleSheet(
            QStringLiteral("color: %1; background: transparent; padding: 4px;")
                .arg(colors.mutedText));
    }
    if (typeDescriptionLabel_)
    {
        typeDescriptionLabel_->setStyleSheet(
            QStringLiteral("color: %1; background: transparent; padding: 6px 2px;")
                .arg(colors.mutedText));
    }
    if (poseBindingInfoLabel_)
    {
        poseBindingInfoLabel_->setStyleSheet(
            QStringLiteral("color: %1; background: transparent;").arg(colors.mutedText));
    }
    if (poseDeltaLabel_)
    {
        poseDeltaLabel_->setStyleSheet(
            QStringLiteral("color: %1; background: transparent; padding-top: 4px;")
                .arg(colors.accent));
    }
    if (cornerStatusLabel_ && !cornersDetected_)
    {
        cornerStatusLabel_->setStyleSheet(
            QStringLiteral("color: %1; background: transparent;").arg(colors.mutedText));
    }
}

void RobotHandEyeModule::onSettingsChanged()
{
    if (loadingSettings_)
    {
        return;
    }

    session_.setBoardParams(currentBoardParams());
    session_.setCameraIntrinsics(currentCameraIntrinsics());
    session_.setRobotEulerType(currentRobotEulerType());
    saveSettings();
    refreshDataManagerState();
    notifyDirty();
}

void RobotHandEyeModule::saveProject()
{
    const QString filePath = QFileDialog::getSaveFileName(
        this, tr("保存工程"), QString(), tr("RobotView 工程 (*.rvproj.json)"));
    if (filePath.isEmpty())
    {
        return;
    }

    session_.setCalibrationType(currentCalibrationType());
    session_.setBoardParams(currentBoardParams());
    session_.setCameraIntrinsics(currentCameraIntrinsics());

    QString message;
    if (!session_.saveProject(filePath, message))
    {
        QMessageBox::warning(this, tr("保存失败"), message);
        return;
    }

    updateStatus(message);
}

void RobotHandEyeModule::loadProject()
{
    const QString filePath = QFileDialog::getOpenFileName(
        this, tr("加载工程"), QString(), tr("RobotView 工程 (*.rvproj.json);;所有文件 (*.*)"));
    if (filePath.isEmpty())
    {
        return;
    }

    QString message;
    if (!session_.loadProject(filePath, message))
    {
        QMessageBox::warning(this, tr("加载失败"), message);
        return;
    }

    syncUiFromSession();
    persistSamples();
    updateStatus(message);
    refreshDataManagerState();
}

void RobotHandEyeModule::resetProjectData()
{
    session_ = RobotCalibrationSession{};
    imagePoseBindings_.clear();
    currentImageFolderPath_.clear();
    imagePaths_.clear();
    currentImageIndex_ = -1;
    currentImagePath_.clear();
    currentDisplayImage_ = QImage();
    currentAnnotatedImage_ = QImage();
    currentCorners_.clear();
    cornersDetected_ = false;
    previewMode_ = PreviewMode::Calibration;
    yoloImagePath_.clear();
    yoloSourceImage_ = QImage();
    yoloAnnotatedImage_ = QImage();
    yoloDepthSegImage_ = QImage();
    yoloSourceBgr_ = cv::Mat();
    yoloCurrentResult_ = RobotYoloSegResult{};
    yoloAllDetections_.clear();
    yoloDetectionRemovedFlags_.clear();
    clearYoloMultiFolderState();
    depthAlignSession_.clear();
    alignPreviewImage_ = QImage();
    alignColorBgr_.release();
    alignDepthMm_.release();
    alignAlignedDepthMm_.release();
    alignDraftPolygon_.clear();
    alignShowResult_ = false;
    refreshDepthAlignPanel();

    syncUiFromSession();
    updateImagePreview();
    updateImageNavigationControls();
    refreshDataManagerState();
    Q_EMIT yoloPointCloudClearRequested();
}

namespace
{
QByteArray maskToPng(const cv::Mat& mask)
{
    if (mask.empty())
    {
        return {};
    }
    cv::Mat gray;
    if (mask.type() == CV_8UC1)
    {
        gray = mask;
    }
    else if (mask.channels() == 3 || mask.channels() == 4)
    {
        cv::cvtColor(mask, gray, mask.channels() == 4 ? cv::COLOR_BGRA2GRAY : cv::COLOR_BGR2GRAY);
    }
    else
    {
        mask.convertTo(gray, CV_8U);
    }
    std::vector<uchar> encoded;
    if (!cv::imencode(".png", gray, encoded))
    {
        return {};
    }
    return QByteArray(reinterpret_cast<const char*>(encoded.data()), static_cast<int>(encoded.size()));
}

cv::Mat maskFromPng(const QByteArray& png)
{
    if (png.isEmpty())
    {
        return {};
    }
    const std::vector<uchar> encoded(png.begin(), png.end());
    return cv::imdecode(encoded, cv::IMREAD_GRAYSCALE);
}

QJsonObject detectionToJson(
    const RobotYoloSegDetection& detection,
    bool removed,
    const QString& maskEntry)
{
    QJsonObject object;
    object.insert(QStringLiteral("classId"), detection.classId);
    object.insert(QStringLiteral("className"), detection.className);
    object.insert(QStringLiteral("confidence"), static_cast<double>(detection.confidence));
    object.insert(QStringLiteral("x"), detection.box.x);
    object.insert(QStringLiteral("y"), detection.box.y);
    object.insert(QStringLiteral("width"), detection.box.width);
    object.insert(QStringLiteral("height"), detection.box.height);
    object.insert(QStringLiteral("removed"), removed);
    if (!maskEntry.isEmpty())
    {
        object.insert(QStringLiteral("mask"), maskEntry);
    }
    return object;
}
}

bool RobotHandEyeModule::saveToProject(RobotJunProjectWriter& writer, QString& errorMessage)
{
    errorMessage.clear();

    session_.setCalibrationType(currentCalibrationType());
    session_.setBoardParams(currentBoardParams());
    session_.setCameraIntrinsics(currentCameraIntrinsics());

    if (!writer.putJson(RobotJun::calibrationEntry(), session_.saveProjectToJson()))
    {
        errorMessage = writer.errorString();
        return false;
    }

    QJsonObject bindingsRoot;
    bindingsRoot.insert(QStringLiteral("folderPath"), currentImageFolderPath_);
    bindingsRoot.insert(QStringLiteral("currentIndex"), currentImageIndex_);
    QJsonArray imagePaths;
    for (const QString& path : imagePaths_)
    {
        imagePaths.append(path);
    }
    bindingsRoot.insert(QStringLiteral("imagePaths"), imagePaths);
    QJsonArray bindings;
    for (auto it = imagePoseBindings_.cbegin(); it != imagePoseBindings_.cend(); ++it)
    {
        QJsonObject item;
        item.insert(QStringLiteral("imagePath"), it.key());
        item.insert(QStringLiteral("pose"), robotJunPoseToJson(it.value()));
        bindings.append(item);
    }
    bindingsRoot.insert(QStringLiteral("bindings"), bindings);
    if (!writer.putJson(RobotJun::calibrationBindingsEntry(), bindingsRoot))
    {
        errorMessage = writer.errorString();
        return false;
    }

    struct SavedYoloImage
    {
        QString rgbPath;
        QString depthPath;
        std::vector<RobotYoloSegDetection> detections;
        std::vector<bool> removed;
    };
    QList<SavedYoloImage> yoloImages;
    const auto appendYoloImage = [&](const QString& rgbPath) {
        if (rgbPath.isEmpty())
        {
            return;
        }
        for (const SavedYoloImage& existing : yoloImages)
        {
            if (existing.rgbPath == rgbPath)
            {
                return;
            }
        }
        SavedYoloImage image;
        image.rgbPath = rgbPath;
        image.depthPath = yoloDepthByRgb_.value(rgbPath);
        if (yoloAllDetectionsByRgb_.contains(rgbPath))
        {
            image.detections = yoloAllDetectionsByRgb_.value(rgbPath);
            image.removed = yoloDetectionFlagsByRgb_.value(rgbPath);
        }
        else if (rgbPath == yoloImagePath_ && !yoloAllDetections_.empty())
        {
            image.detections = yoloAllDetections_;
            image.removed = yoloDetectionRemovedFlags_;
        }
        else if (yoloResultCache_.contains(rgbPath))
        {
            image.detections = yoloResultCache_.value(rgbPath).detections;
            image.removed.assign(image.detections.size(), false);
        }
        yoloImages.append(image);
    };
    if (!yoloRgbPaths_.isEmpty())
    {
        for (const QString& rgbPath : yoloRgbPaths_)
        {
            appendYoloImage(rgbPath);
        }
    }
    else
    {
        appendYoloImage(yoloImagePath_);
    }

    QJsonObject yoloRoot;
    yoloRoot.insert(
        QStringLiteral("multiFolder"),
        yoloSegPanel_ && yoloSegPanel_->isMultiFolderMode());
    yoloRoot.insert(QStringLiteral("folderPath"), yoloFolderPath_);
    yoloRoot.insert(QStringLiteral("currentIndex"), yoloCurrentRgbIndex_);
    QJsonArray yoloImageArray;
    for (int imageIndex = 0; imageIndex < yoloImages.size(); ++imageIndex)
    {
        const SavedYoloImage& image = yoloImages.at(imageIndex);
        QJsonObject imageObject;
        imageObject.insert(QStringLiteral("rgbPath"), image.rgbPath);
        imageObject.insert(QStringLiteral("depthPath"), image.depthPath);
        QJsonArray detections;
        for (int detectionIndex = 0; detectionIndex < static_cast<int>(image.detections.size()); ++detectionIndex)
        {
            const bool removed = detectionIndex < static_cast<int>(image.removed.size())
                && image.removed[static_cast<std::size_t>(detectionIndex)];
            QString maskEntry;
            const QByteArray png = maskToPng(image.detections[static_cast<std::size_t>(detectionIndex)].mask);
            if (!png.isEmpty())
            {
                maskEntry = RobotJun::yoloMaskEntry(QString::number(imageIndex), detectionIndex);
                if (!writer.putBlob(maskEntry, png))
                {
                    errorMessage = writer.errorString();
                    return false;
                }
            }
            detections.append(detectionToJson(
                image.detections[static_cast<std::size_t>(detectionIndex)],
                removed,
                maskEntry));
        }
        imageObject.insert(QStringLiteral("detections"), detections);
        yoloImageArray.append(imageObject);
    }
    yoloRoot.insert(QStringLiteral("images"), yoloImageArray);
    if (!writer.putJson(RobotJun::yoloSessionEntry(), yoloRoot))
    {
        errorMessage = writer.errorString();
        return false;
    }

    applyDepthAlignParametersFromPanel();
    if (!writer.putJson(RobotJun::depthColorAlignEntry(), depthAlignSession_.toJson()))
    {
        errorMessage = writer.errorString();
        return false;
    }

    writer.markSection(RobotJun::calibrationSection());
    return true;
}

bool RobotHandEyeModule::loadFromProject(RobotJunProjectReader& reader, QString& errorMessage)
{
    errorMessage.clear();
    if (!reader.hasSection(RobotJun::calibrationSection()))
    {
        return true;
    }

    bool ok = false;
    const QJsonObject root = reader.jsonObject(RobotJun::calibrationEntry(), &ok);
    if (!ok)
    {
        errorMessage = tr("工程包缺少标定数据：%1").arg(RobotJun::calibrationEntry());
        return false;
    }

    QString message;
    if (!session_.loadProjectFromJson(root, message))
    {
        errorMessage = message;
        return false;
    }

    syncUiFromSession();
    persistSamples();

    bool bindingsOk = false;
    const QJsonObject bindingsRoot = reader.jsonObject(RobotJun::calibrationBindingsEntry(), &bindingsOk);
    if (bindingsOk)
    {
        imagePoseBindings_.clear();
        currentImageFolderPath_ = bindingsRoot.value(QStringLiteral("folderPath")).toString();
        imagePaths_.clear();
        for (const QJsonValue& value : bindingsRoot.value(QStringLiteral("imagePaths")).toArray())
        {
            imagePaths_.append(value.toString());
        }
        for (const QJsonValue& value : bindingsRoot.value(QStringLiteral("bindings")).toArray())
        {
            const QJsonObject item = value.toObject();
            const QString imagePath = item.value(QStringLiteral("imagePath")).toString();
            if (!imagePath.isEmpty())
            {
                imagePoseBindings_.insert(imagePath, robotJunPoseFromJson(item.value(QStringLiteral("pose")).toObject()));
            }
        }
        if (!imagePaths_.isEmpty())
        {
            const int index = qBound(0, bindingsRoot.value(QStringLiteral("currentIndex")).toInt(0), imagePaths_.size() - 1);
            if (QFileInfo::exists(imagePaths_.at(index)))
            {
                loadImageAtIndex(index);
            }
            else
            {
                currentImageIndex_ = index;
                currentImagePath_ = imagePaths_.at(index);
                updateImageNavigationControls();
            }
        }
    }

    bool yoloOk = false;
    const QJsonObject yoloRoot = reader.jsonObject(RobotJun::yoloSessionEntry(), &yoloOk);
    if (yoloOk)
    {
        clearYoloMultiFolderState();
        const bool multiFolder = yoloRoot.value(QStringLiteral("multiFolder")).toBool();
        yoloFolderPath_ = yoloRoot.value(QStringLiteral("folderPath")).toString();
        if (yoloSegPanel_)
        {
            yoloSegPanel_->restoreInputMode(
                multiFolder
                    ? RobotYoloSegPanelWidget::InputMode::MultiFolder
                    : RobotYoloSegPanelWidget::InputMode::Single);
        }

        int pairedDepthCount = 0;
        for (const QJsonValue& value : yoloRoot.value(QStringLiteral("images")).toArray())
        {
            const QJsonObject imageObject = value.toObject();
            const QString rgbPath = imageObject.value(QStringLiteral("rgbPath")).toString();
            const QString depthPath = imageObject.value(QStringLiteral("depthPath")).toString();
            if (rgbPath.isEmpty())
            {
                continue;
            }
            yoloRgbPaths_.append(rgbPath);
            if (!depthPath.isEmpty())
            {
                yoloDepthByRgb_.insert(rgbPath, depthPath);
                ++pairedDepthCount;
            }

            std::vector<RobotYoloSegDetection> allDetections;
            std::vector<bool> removedFlags;
            std::vector<RobotYoloSegDetection> activeDetections;
            for (const QJsonValue& detectionValue : imageObject.value(QStringLiteral("detections")).toArray())
            {
                const QJsonObject detectionObject = detectionValue.toObject();
                RobotYoloSegDetection detection;
                detection.classId = detectionObject.value(QStringLiteral("classId")).toInt(-1);
                detection.className = detectionObject.value(QStringLiteral("className")).toString();
                detection.confidence = static_cast<float>(detectionObject.value(QStringLiteral("confidence")).toDouble());
                detection.box = cv::Rect(
                    detectionObject.value(QStringLiteral("x")).toInt(),
                    detectionObject.value(QStringLiteral("y")).toInt(),
                    detectionObject.value(QStringLiteral("width")).toInt(),
                    detectionObject.value(QStringLiteral("height")).toInt());
                const QString maskEntry = detectionObject.value(QStringLiteral("mask")).toString();
                if (!maskEntry.isEmpty())
                {
                    bool maskOk = false;
                    const QByteArray png = reader.blob(maskEntry, &maskOk);
                    if (maskOk)
                    {
                        detection.mask = maskFromPng(png);
                    }
                }
                const bool removed = detectionObject.value(QStringLiteral("removed")).toBool();
                allDetections.push_back(detection);
                removedFlags.push_back(removed);
                if (!removed)
                {
                    activeDetections.push_back(detection);
                }
            }
            yoloAllDetectionsByRgb_.insert(rgbPath, allDetections);
            yoloDetectionFlagsByRgb_.insert(rgbPath, removedFlags);
            RobotYoloSegResult result;
            result.success = !activeDetections.empty();
            result.detections = activeDetections;
            yoloResultCache_.insert(rgbPath, result);
        }

        if (yoloSegPanel_ && multiFolder)
        {
            yoloSegPanel_->setFolderScanResult(yoloFolderPath_, yoloRgbPaths_.size(), pairedDepthCount);
        }
        if (!yoloRgbPaths_.isEmpty())
        {
            const int index = qBound(
                0,
                yoloRoot.value(QStringLiteral("currentIndex")).toInt(0),
                yoloRgbPaths_.size() - 1);
            yoloCurrentRgbIndex_ = index;
            if (QFileInfo::exists(yoloRgbPaths_.at(index)))
            {
                loadYoloImageAtIndex(index, false);
            }
            else if (yoloSegPanel_)
            {
                yoloSegPanel_->setStatusText(
                    tr("工程中的 YOLO 图像不在原路径：%1").arg(yoloRgbPaths_.at(index)));
            }
        }
        updateYoloPoseBindingSummary();
    }

    bool alignOk = false;
    const QJsonObject alignRoot = reader.jsonObject(RobotJun::depthColorAlignEntry(), &alignOk);
    if (alignOk)
    {
        QString alignMessage;
        if (!depthAlignSession_.fromJson(alignRoot, alignMessage))
        {
            errorMessage = alignMessage;
            return false;
        }
        refreshDepthAlignPanel();
        if (depthAlignSession_.currentIndex() >= 0)
        {
            prepareAndShowDepthAlignPose(depthAlignSession_.currentIndex());
        }
    }

    refreshDataManagerState();
    return true;
}

void RobotHandEyeModule::exportResult()
{
    const QString defaultPath = RobotCalibrationResultStore::latestResultFilePath();
    const QString filePath = QFileDialog::getSaveFileName(
        this,
        tr("导出标定结果"),
        defaultPath,
        tr("JSON 文件 (*.json);;文本文件 (*.txt);;所有文件 (*.*)"));
    if (filePath.isEmpty())
    {
        return;
    }

    if (filePath.endsWith(QStringLiteral(".json"), Qt::CaseInsensitive))
    {
        QString savedPath;
        if (!RobotCalibrationResultStore::saveLatest(
                session_.calibrationType(),
                session_.resultTransform(),
                session_.lastResult(),
                static_cast<int>(session_.samples().size()),
                savedPath))
        {
            QMessageBox::warning(this, tr("导出失败"), tr("无法写入 JSON 文件。"));
            return;
        }

        if (savedPath != filePath)
        {
            if (QFile::exists(filePath))
            {
                QFile::remove(filePath);
            }
            QFile::copy(savedPath, filePath);
        }

        updateStatus(tr("标定结果已导出: %1").arg(filePath));
        return;
    }

    QFile file(filePath);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text))
    {
        QMessageBox::warning(this, tr("导出失败"), tr("无法写入文件。"));
        return;
    }

    const auto& result = session_.lastResult();
    QTextStream stream(&file);
    stream << "CalibrationType: " << calibrationTypeToString(session_.calibrationType()) << "\n";
    stream << "SampleCount: " << session_.samples().size() << "\n";
    stream << "Transform:\n";
    stream << session_.resultTransform().toString() << "\n";
    stream << "MeanSampleErrorMm: " << result.meanSampleErrorMm << "\n";
    stream << "MaxSampleErrorMm: " << result.maxSampleErrorMm << "\n";
    stream << "TranslationErrorMm: " << result.translationErrorMm << "\n";

    updateStatus(tr("标定结果已导出: %1").arg(filePath));
}

void RobotHandEyeModule::setupDepthAlignPanel()
{
    depthAlignPanel_ = new RobotDepthColorAlignPanelWidget;
    connect(depthAlignPanel_, &RobotDepthColorAlignPanelWidget::loadFolderRequested, this, &RobotHandEyeModule::onDepthAlignLoadFolder);
    connect(depthAlignPanel_, &RobotDepthColorAlignPanelWidget::addPairRequested, this, &RobotHandEyeModule::onDepthAlignAddPair);
    connect(depthAlignPanel_, &RobotDepthColorAlignPanelWidget::recircleRequested, this, &RobotHandEyeModule::onDepthAlignRecircle);
    connect(depthAlignPanel_, &RobotDepthColorAlignPanelWidget::solveAndAlignRequested, this, &RobotHandEyeModule::onDepthAlignSolveAndAlign);
    connect(depthAlignPanel_, &RobotDepthColorAlignPanelWidget::showAlignResultRequested, this, &RobotHandEyeModule::onDepthAlignShowResult);
    connect(depthAlignPanel_, &RobotDepthColorAlignPanelWidget::exportAlignedRequested, this, &RobotHandEyeModule::onDepthAlignExport);
    connect(depthAlignPanel_, &RobotDepthColorAlignPanelWidget::poseSelected, this, &RobotHandEyeModule::onDepthAlignPoseSelected);
    connect(depthAlignPanel_, &RobotDepthColorAlignPanelWidget::parametersChanged, this, &RobotHandEyeModule::onDepthAlignParametersChanged);

    QString message;
    if (depthAlignSession_.loadSettings(message))
    {
        refreshDepthAlignPanel();
    }
    else
    {
        RobotCameraIntrinsics color = currentCameraIntrinsics();
        if (qFuzzyCompare(color.fx, 800.0) && qFuzzyCompare(color.cx, 320.0))
        {
            RobotYoloUiSettings yoloSettings;
            if (RobotYoloSettingsStore::load(yoloSettings))
            {
                color.fx = yoloSettings.intrinsics.fx;
                color.fy = yoloSettings.intrinsics.fy;
                color.cx = yoloSettings.intrinsics.cx;
                color.cy = yoloSettings.intrinsics.cy;
            }
        }
        depthAlignSession_.setColorIntrinsics(color);
        depthAlignSession_.setDepthSameAsColor(true);
        depthAlignSession_.setBoardParams(currentBoardParams());
        refreshDepthAlignPanel();
    }
}

void RobotHandEyeModule::applyDepthAlignParametersFromPanel()
{
    if (!depthAlignPanel_)
    {
        return;
    }
    depthAlignSession_.setColorIntrinsics(depthAlignPanel_->colorIntrinsics());
    depthAlignSession_.setDepthSameAsColor(depthAlignPanel_->depthSameAsColor());
    depthAlignSession_.setDepthIntrinsics(depthAlignPanel_->depthIntrinsics());
    depthAlignSession_.setBoardParams(depthAlignPanel_->boardParams());
    depthAlignSession_.setDepthMmScale(depthAlignPanel_->depthMmScale());
}

void RobotHandEyeModule::refreshDepthAlignPanel()
{
    if (!depthAlignPanel_)
    {
        return;
    }
    depthAlignPanel_->setColorIntrinsics(depthAlignSession_.colorIntrinsics());
    depthAlignPanel_->setDepthIntrinsics(depthAlignSession_.depthIntrinsics(), depthAlignSession_.depthSameAsColor());
    depthAlignPanel_->setBoardParams(depthAlignSession_.boardParams());
    depthAlignPanel_->setDepthMmScale(depthAlignSession_.depthMmScale());

    QStringList rows;
    for (const RobotDepthColorAlignPose& pose : depthAlignSession_.poses())
    {
        rows << tr("%1 | %2")
                    .arg(QFileInfo(pose.colorPath).fileName(), pose.statusText);
    }
    depthAlignPanel_->setPoseRows(rows, depthAlignSession_.currentIndex());
    depthAlignPanel_->setResultText(formatDepthAlignExtrinsics());
    depthAlignPanel_->setAlignResultVisible(alignShowResult_ && depthAlignSession_.extrinsics().valid);
}

QString RobotHandEyeModule::formatDepthAlignExtrinsics() const
{
    const RobotDepthColorExtrinsics extrinsics = depthAlignSession_.extrinsics();
    if (!extrinsics.valid)
    {
        return tr("尚未求解外参");
    }
    return tr("R_CD = [%1 %2 %3; %4 %5 %6; %7 %8 %9]\nt_CD = (%10, %11, %12) mm\nRMS = %13 mm")
        .arg(extrinsics.rotation(0, 0), 0, 'f', 5)
        .arg(extrinsics.rotation(0, 1), 0, 'f', 5)
        .arg(extrinsics.rotation(0, 2), 0, 'f', 5)
        .arg(extrinsics.rotation(1, 0), 0, 'f', 5)
        .arg(extrinsics.rotation(1, 1), 0, 'f', 5)
        .arg(extrinsics.rotation(1, 2), 0, 'f', 5)
        .arg(extrinsics.rotation(2, 0), 0, 'f', 5)
        .arg(extrinsics.rotation(2, 1), 0, 'f', 5)
        .arg(extrinsics.rotation(2, 2), 0, 'f', 5)
        .arg(extrinsics.translationMm[0], 0, 'f', 3)
        .arg(extrinsics.translationMm[1], 0, 'f', 3)
        .arg(extrinsics.translationMm[2], 0, 'f', 3)
        .arg(extrinsics.rmsMm, 0, 'f', 3);
}

QString RobotHandEyeModule::depthAlignGuideText() const
{
    const int total = static_cast<int>(depthAlignSession_.poses().size());
    if (total <= 0)
    {
        return tr("请先加载成对的彩色图和深度图。");
    }
    const int index = depthAlignSession_.currentIndex();
    if (index < 0)
    {
        return tr("请选择一组姿态。");
    }
    const RobotDepthColorAlignPose& pose = depthAlignSession_.poses().at(static_cast<size_t>(index));
    if (!pose.colorPlaneReady)
    {
        return pose.statusText.isEmpty()
            ? tr("当前组未检出角点，请检查标定板参数。")
            : pose.statusText;
    }
    if (!pose.polygonClosed)
    {
        return tr("请在深度图上圈选标定板，左键加点，右键闭合。");
    }
    if (!pose.depthPlaneReady)
    {
        return pose.statusText.isEmpty() ? tr("当前组深度平面尚未拟合。") : pose.statusText;
    }
    const int ready = depthAlignSession_.readyPoseCount();
    if (depthAlignSession_.extrinsics().valid)
    {
        return tr("外参已求出。已就绪 %1 / %2 组，可查看对齐结果或导出。").arg(ready).arg(total);
    }
    if (ready < 3)
    {
        return tr("当前组已就绪。已就绪 %1 / %2 组，求解至少需要 3 组。").arg(ready).arg(total);
    }
    return tr("已就绪 %1 / %2 组，可以求解并对齐。").arg(ready).arg(total);
}

void RobotHandEyeModule::chooseDepthAlignPreview()
{
    const int index = depthAlignSession_.currentIndex();
    if (index < 0)
    {
        alignImageView_ = AlignImageView::ColorCorners;
        return;
    }
    const RobotDepthColorAlignPose& pose = depthAlignSession_.poses().at(static_cast<size_t>(index));
    if (alignShowResult_ && depthAlignSession_.extrinsics().valid && !alignAlignedDepthMm_.empty())
    {
        alignImageView_ = AlignImageView::OverlayAfter;
        return;
    }
    if (!pose.colorPlaneReady)
    {
        alignImageView_ = AlignImageView::ColorCorners;
        return;
    }
    if (!pose.polygonClosed || !pose.depthPlaneReady)
    {
        alignImageView_ = AlignImageView::DepthPolygon;
        return;
    }
    alignImageView_ = AlignImageView::ColorCorners;
}

void RobotHandEyeModule::showDepthAlignPose(int index)
{
    if (!depthAlignSession_.setCurrentIndex(index))
    {
        return;
    }
    const RobotDepthColorAlignPose& pose = depthAlignSession_.poses().at(static_cast<size_t>(index));
    QString message;
    alignColorBgr_.release();
    alignDepthMm_.release();
    alignAlignedDepthMm_.release();
    alignDraftPolygon_ = pose.polygon;
    if (!depthAlignSession_.loadColorBgr(pose.colorPath, alignColorBgr_, message))
    {
        if (depthAlignPanel_)
        {
            depthAlignPanel_->setStatusText(message);
        }
        alignPreviewImage_ = QImage();
        previewMode_ = PreviewMode::DepthAlign;
        updateImagePreview();
        refreshDepthAlignPanel();
        return;
    }
    depthAlignSession_.loadDepthMillimeters(pose.depthPath, alignDepthMm_, message);
    previewMode_ = PreviewMode::DepthAlign;
    if (alignShowResult_ && depthAlignSession_.extrinsics().valid)
    {
        QString alignMessage;
        depthAlignSession_.alignCurrent(alignAlignedDepthMm_, alignMessage);
    }
    chooseDepthAlignPreview();
    rebuildDepthAlignPreview();
    refreshDepthAlignPanel();
    if (depthAlignPanel_)
    {
        depthAlignPanel_->setStatusText(depthAlignGuideText());
    }
    updateImageNavigationControls();
}

void RobotHandEyeModule::prepareAndShowDepthAlignPose(int index)
{
    if (!depthAlignSession_.setCurrentIndex(index))
    {
        return;
    }
    QString message;
    depthAlignSession_.prepareCurrentPose(message);
    showDepthAlignPose(index);
    if (depthAlignPanel_ && !message.isEmpty() && !depthAlignSession_.poses().at(static_cast<size_t>(index)).colorPlaneReady)
    {
        depthAlignPanel_->setStatusText(message);
    }
}

void RobotHandEyeModule::rebuildDepthAlignPreview()
{
    cv::Mat preview;
    if (alignImageView_ == AlignImageView::DepthPolygon)
    {
        if (!alignDepthMm_.empty())
        {
            preview = RobotDepthPointCloudBuilder::depthToDisplayBgr(alignDepthMm_);
        }
        const std::vector<cv::Point2f>& polygon = alignDraftPolygon_;
        for (size_t i = 0; i < polygon.size(); ++i)
        {
            cv::circle(preview, polygon[i], 4, cv::Scalar(0, 255, 255), -1);
            if (i > 0)
            {
                cv::line(preview, polygon[i - 1], polygon[i], cv::Scalar(0, 255, 0), 2);
            }
        }
        const int index = depthAlignSession_.currentIndex();
        if (index >= 0 && depthAlignSession_.poses().at(static_cast<size_t>(index)).polygonClosed && polygon.size() >= 3)
        {
            cv::line(preview, polygon.back(), polygon.front(), cv::Scalar(0, 255, 0), 2);
        }
    }
    else if (alignImageView_ == AlignImageView::OverlayBefore)
    {
        preview = RobotDepthColorAligner::renderDepthEdgesOnColor(alignColorBgr_, alignDepthMm_);
    }
    else if (alignImageView_ == AlignImageView::OverlayAfter)
    {
        preview = RobotDepthColorAligner::renderDepthEdgesOnColor(alignColorBgr_, alignAlignedDepthMm_);
    }
    else
    {
        preview = alignColorBgr_.clone();
        const int index = depthAlignSession_.currentIndex();
        if (index >= 0)
        {
            const RobotDepthColorAlignPose& pose = depthAlignSession_.poses().at(static_cast<size_t>(index));
            if (pose.cornersDetected && !pose.corners.empty())
            {
                cv::drawChessboardCorners(
                    preview,
                    cv::Size(depthAlignSession_.boardParams().innerCornerCols(), depthAlignSession_.boardParams().innerCornerRows()),
                    pose.corners,
                    true);
            }
        }
    }

    alignPreviewImage_ = preview.empty() ? QImage() : RobotColorImageLoader::toQImage(preview);
    updateImagePreview();
}

bool RobotHandEyeModule::mapAlignPreviewClick(const QPoint& labelPos, cv::Point2f& imagePoint) const
{
    if (!imageLabel_ || alignPreviewImage_.isNull() || imageLabel_->width() <= 0 || imageLabel_->height() <= 0)
    {
        return false;
    }
    const double x = static_cast<double>(labelPos.x()) * alignPreviewImage_.width() / imageLabel_->width();
    const double y = static_cast<double>(labelPos.y()) * alignPreviewImage_.height() / imageLabel_->height();
    if (x < 0.0 || y < 0.0 || x >= alignPreviewImage_.width() || y >= alignPreviewImage_.height())
    {
        return false;
    }
    imagePoint = cv::Point2f(static_cast<float>(x), static_cast<float>(y));
    return true;
}

void RobotHandEyeModule::handleDepthAlignClick(const QPoint& labelPos, bool closePolygon)
{
    cv::Point2f imagePoint;
    if (!mapAlignPreviewClick(labelPos, imagePoint))
    {
        return;
    }
    if (!closePolygon)
    {
        alignDraftPolygon_.push_back(imagePoint);
    }
    QString message;
    depthAlignSession_.setCurrentPolygon(alignDraftPolygon_, closePolygon || alignDraftPolygon_.size() >= 3 && closePolygon, message);
    if (closePolygon)
    {
        depthAlignSession_.setCurrentPolygon(alignDraftPolygon_, true, message);
    }
    if (closePolygon)
    {
        QString fitMessage;
        if (!depthAlignSession_.fitCurrentPlanes(fitMessage))
        {
            rebuildDepthAlignPreview();
            refreshDepthAlignPanel();
            if (depthAlignPanel_)
            {
                depthAlignPanel_->setStatusText(fitMessage);
            }
            QMessageBox::information(this, tr("圈选板面"), fitMessage);
            return;
        }
        alignShowResult_ = false;
        chooseDepthAlignPreview();
    }
    rebuildDepthAlignPreview();
    refreshDepthAlignPanel();
    if (depthAlignPanel_)
    {
        depthAlignPanel_->setStatusText(closePolygon ? depthAlignGuideText() : tr("已添加圈选点，右键闭合。"));
    }
}

void RobotHandEyeModule::onDepthAlignLoadFolder()
{
    const QString folder = QFileDialog::getExistingDirectory(this, tr("选择姿态文件夹"), depthAlignSession_.folderPath());
    if (folder.isEmpty())
    {
        return;
    }
    applyDepthAlignParametersFromPanel();
    QString message;
    if (!depthAlignSession_.loadFolder(folder, message))
    {
        QMessageBox::warning(this, tr("加载失败"), message);
        return;
    }
    alignShowResult_ = false;
    prepareAndShowDepthAlignPose(0);
}

void RobotHandEyeModule::onDepthAlignAddPair()
{
    const QString colorPath = QFileDialog::getOpenFileName(this, tr("选择彩色图"), QString(), tr("图像 (*.png *.jpg *.jpeg *.bmp *.tif *.tiff)"));
    if (colorPath.isEmpty())
    {
        return;
    }
    QString depthPath = RobotDepthColorAlignSession::pairedDepthPath(colorPath);
    if (depthPath.isEmpty())
    {
        depthPath = QFileDialog::getOpenFileName(this, tr("选择深度图"), QFileInfo(colorPath).absolutePath(), tr("深度图 (*.png *.tif *.tiff *.exr)"));
    }
    if (depthPath.isEmpty())
    {
        return;
    }
    applyDepthAlignParametersFromPanel();
    QString message;
    if (!depthAlignSession_.addPose(colorPath, depthPath, message))
    {
        QMessageBox::warning(this, tr("添加失败"), message);
        return;
    }
    alignShowResult_ = false;
    prepareAndShowDepthAlignPose(depthAlignSession_.currentIndex());
}

void RobotHandEyeModule::onDepthAlignRecircle()
{
    if (depthAlignSession_.currentIndex() < 0)
    {
        return;
    }
    depthAlignSession_.clearCurrentPolygon();
    alignDraftPolygon_.clear();
    alignShowResult_ = false;
    alignImageView_ = AlignImageView::DepthPolygon;
    rebuildDepthAlignPreview();
    refreshDepthAlignPanel();
    if (depthAlignPanel_)
    {
        depthAlignPanel_->setStatusText(tr("请重新圈选当前组标定板，右键闭合。"));
    }
}

void RobotHandEyeModule::onDepthAlignSolveAndAlign()
{
    applyDepthAlignParametersFromPanel();
    QString message;
    const bool ok = depthAlignSession_.solve(message);
    if (!ok)
    {
        refreshDepthAlignPanel();
        if (depthAlignPanel_)
        {
            depthAlignPanel_->setStatusText(message);
            depthAlignPanel_->setResultText(message);
        }
        QMessageBox::information(this, tr("求解并对齐"), message);
        return;
    }

    QString alignMessage;
    if (!depthAlignSession_.alignCurrent(alignAlignedDepthMm_, alignMessage))
    {
        refreshDepthAlignPanel();
        if (depthAlignPanel_)
        {
            depthAlignPanel_->setStatusText(alignMessage);
            depthAlignPanel_->setResultText(formatDepthAlignExtrinsics());
        }
        QMessageBox::information(this, tr("求解并对齐"), alignMessage);
        return;
    }

    alignShowResult_ = true;
    chooseDepthAlignPreview();
    rebuildDepthAlignPreview();
    refreshDepthAlignPanel();
    if (depthAlignPanel_)
    {
        depthAlignPanel_->setStatusText(message);
        depthAlignPanel_->setResultText(formatDepthAlignExtrinsics());
    }
}

void RobotHandEyeModule::onDepthAlignShowResult()
{
    if (!depthAlignSession_.extrinsics().valid)
    {
        alignShowResult_ = false;
        if (depthAlignPanel_)
        {
            depthAlignPanel_->setAlignResultVisible(false);
            depthAlignPanel_->setStatusText(tr("请先求解并对齐。"));
        }
        return;
    }

    alignShowResult_ = !alignShowResult_;
    if (alignShowResult_ && alignAlignedDepthMm_.empty())
    {
        QString message;
        if (!depthAlignSession_.alignCurrent(alignAlignedDepthMm_, message))
        {
            alignShowResult_ = false;
            if (depthAlignPanel_)
            {
                depthAlignPanel_->setStatusText(message);
            }
            QMessageBox::information(this, tr("查看对齐结果"), message);
            chooseDepthAlignPreview();
            rebuildDepthAlignPreview();
            refreshDepthAlignPanel();
            return;
        }
    }
    chooseDepthAlignPreview();
    rebuildDepthAlignPreview();
    refreshDepthAlignPanel();
    if (depthAlignPanel_)
    {
        depthAlignPanel_->setStatusText(alignShowResult_ ? tr("正在显示对齐后的深度边缘。") : depthAlignGuideText());
    }
}

void RobotHandEyeModule::onDepthAlignExport()
{
    if (alignAlignedDepthMm_.empty())
    {
        QString message;
        if (!depthAlignSession_.extrinsics().valid || !depthAlignSession_.alignCurrent(alignAlignedDepthMm_, message))
        {
            QMessageBox::information(this, tr("导出对齐深度"), message.isEmpty() ? tr("请先求解并对齐。") : message);
            return;
        }
    }
    if (alignAlignedDepthMm_.empty())
    {
        return;
    }
    const QString path = QFileDialog::getSaveFileName(this, tr("导出对齐深度"), QString(), tr("TIFF (*.tif *.tiff)"));
    if (path.isEmpty())
    {
        return;
    }
    std::vector<uchar> encoded;
    if (!cv::imencode(".tiff", alignAlignedDepthMm_, encoded))
    {
        QMessageBox::warning(this, tr("导出失败"), tr("无法编码对齐深度。"));
        return;
    }
    QFile outFile(path);
    if (!outFile.open(QIODevice::WriteOnly | QIODevice::Truncate)
        || outFile.write(reinterpret_cast<const char*>(encoded.data()), static_cast<qint64>(encoded.size()))
            != static_cast<qint64>(encoded.size()))
    {
        QMessageBox::warning(this, tr("导出失败"), tr("无法写入对齐深度。"));
        return;
    }
    if (depthAlignPanel_)
    {
        depthAlignPanel_->setStatusText(tr("已导出对齐深度：%1").arg(path));
    }
}

void RobotHandEyeModule::onDepthAlignPoseSelected(int index)
{
    if (index >= 0)
    {
        prepareAndShowDepthAlignPose(index);
    }
}

void RobotHandEyeModule::onDepthAlignParametersChanged()
{
    applyDepthAlignParametersFromPanel();
    depthAlignSession_.invalidateObservations();
    alignShowResult_ = false;
    alignAlignedDepthMm_.release();
    if (depthAlignSession_.currentIndex() >= 0)
    {
        prepareAndShowDepthAlignPose(depthAlignSession_.currentIndex());
        return;
    }
    refreshDepthAlignPanel();
}
