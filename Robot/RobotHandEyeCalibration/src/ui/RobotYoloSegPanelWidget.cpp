#include "ui/RobotYoloSegPanelWidget.h"

#include "app/RobotAppPaths.h"
#include "io/RobotYoloSettingsStore.h"
#include "ui/RobotInputEditHelper.h"
#include "vision/RobotDepthImageInfo.h"
#include "vision/RobotDepthPointCloudBuilder.h"
#include "vision/RobotColorImageLoader.h"

#include <QCheckBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QLineEdit>
#include <QFileInfo>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QStackedWidget>
#include <QVBoxLayout>

RobotYoloSegPanelWidget::RobotYoloSegPanelWidget(QWidget* parent)
    : QWidget(parent)
{
    setupUi();
}

void RobotYoloSegPanelWidget::setupUi()
{
    auto* rootLayout = new QVBoxLayout(this);

    auto* hint = new QLabel(tr(
        "彩色/灰度图与深度图像素一一对应；YOLO seg 分割区域映射到深度图同像素位置反投影为点云（红=特征，绿=背景）。"
        "推理完成后可在预览区切换「RGB 分割 / 深度映射」查看对应关系；深度反投影仅需 fx/fy/cx/cy。"));
    hint->setWordWrap(true);
    rootLayout->addWidget(hint);

    auto* pageSwitchLayout = new QHBoxLayout;
    pageSwitchLayout->setSpacing(8);
    singleModePageButton_ = new QPushButton(tr("界面一：单张识别"));
    multiModePageButton_ = new QPushButton(tr("界面二：多张照片"));
    singleModePageButton_->setCheckable(true);
    multiModePageButton_->setCheckable(true);
    singleModePageButton_->setChecked(true);
    pageSwitchLayout->addWidget(singleModePageButton_);
    pageSwitchLayout->addWidget(multiModePageButton_);
    pageSwitchLayout->addStretch(1);
    rootLayout->addLayout(pageSwitchLayout);

    panelStack_ = new QStackedWidget;

    auto* singlePage = new QWidget;
    auto* singleLayout = new QVBoxLayout(singlePage);
    singleLayout->setContentsMargins(0, 0, 0, 0);
    singleLayout->setSpacing(6);

    auto* singleImageRow = new QHBoxLayout;
    selectImageButton_ = new QPushButton(tr("选择图片"));
    selectDepthButton_ = new QPushButton(tr("选择深度图"));
    singleImageRow->addWidget(selectImageButton_);
    singleImageRow->addWidget(selectDepthButton_);
    singleImageRow->addStretch(1);
    singleLayout->addLayout(singleImageRow);

    imagePathLabel_ = new QLabel(tr("未选择图片"));
    imagePathLabel_->setWordWrap(true);
    singleLayout->addWidget(imagePathLabel_);

    imageFormatLabel_ = new QLabel;
    imageFormatLabel_->setWordWrap(true);
    imageFormatLabel_->setStyleSheet(QStringLiteral("color: #555;"));
    singleLayout->addWidget(imageFormatLabel_);

    depthPathLabel_ = new QLabel(tr("未选择深度图（推理后将仅显示 2D 分割）"));
    depthPathLabel_->setWordWrap(true);
    singleLayout->addWidget(depthPathLabel_);

    depthFormatLabel_ = new QLabel;
    depthFormatLabel_->setWordWrap(true);
    depthFormatLabel_->setStyleSheet(QStringLiteral("color: #555;"));
    singleLayout->addWidget(depthFormatLabel_);

    imageResolutionLabel_ = new QLabel(tr("图片分辨率: -"));
    imageResolutionLabel_->setWordWrap(true);
    singleLayout->addWidget(imageResolutionLabel_);
    singleLayout->addStretch(1);

    auto* multiPage = new QWidget;
    auto* multiLayout = new QVBoxLayout(multiPage);
    multiLayout->setContentsMargins(0, 0, 0, 0);
    multiLayout->setSpacing(6);

    auto* multiHint = new QLabel(tr(
        "选择一个文件夹，其中包含成对的 RGB 图与深度图。"
        "命名约定：rgb_*.png 对应 depth_*.png（其余后缀相同）。"
        "每张 RGB 需记录拍摄时的末端位姿；批量推理后合并到工件坐标系（眼在手外）。"));
    multiHint->setWordWrap(true);
    multiLayout->addWidget(multiHint);

    selectFolderButton_ = new QPushButton(tr("选择文件夹"));
    multiLayout->addWidget(selectFolderButton_);

    folderPathLabel_ = new QLabel(tr("未选择文件夹"));
    folderPathLabel_->setWordWrap(true);
    multiLayout->addWidget(folderPathLabel_);

    folderPairCountLabel_ = new QLabel(tr("RGB/深度配对: -"));
    folderPairCountLabel_->setWordWrap(true);
    multiLayout->addWidget(folderPairCountLabel_);

    poseBindingLabel_ = new QLabel(tr("末端位姿: -"));
    poseBindingLabel_->setWordWrap(true);
    multiLayout->addWidget(poseBindingLabel_);

    recordPoseButton_ = new QPushButton(tr("记录当前图末端位姿"));
    multiLayout->addWidget(recordPoseButton_);

    mergeCloudButton_ = new QPushButton(tr("合并为工件点云"));
    mergeCloudButton_->setEnabled(false);
    multiLayout->addWidget(mergeCloudButton_);

    auto* voxelRow = new QHBoxLayout;
    voxelCheck_ = new QCheckBox(tr("体素抽稀"));
    voxelCheck_->setChecked(true);
    voxelSpin_ = new QDoubleSpinBox;
    voxelSpin_->setRange(1.0, 50.0);
    voxelSpin_->setDecimals(1);
    voxelSpin_->setSingleStep(1.0);
    voxelSpin_->setValue(5.0);
    voxelSpin_->setSuffix(tr(" mm"));
    voxelRow->addWidget(voxelCheck_);
    voxelRow->addWidget(voxelSpin_);
    voxelRow->addStretch(1);
    multiLayout->addLayout(voxelRow);
    multiLayout->addStretch(1);

    panelStack_->addWidget(singlePage);
    panelStack_->addWidget(multiPage);
    rootLayout->addWidget(panelStack_, 1);

    auto* actionRow = new QHBoxLayout;
    loadModelButton_ = new QPushButton(tr("选择模型并加载"));
    inferButton_ = new QPushButton(tr("推理"));
    inferButton_->setEnabled(false);
    viewResultsButton_ = new QPushButton(tr("查看检测结果"));
    viewResultsButton_->setEnabled(false);
    actionRow->addWidget(loadModelButton_);
    actionRow->addWidget(inferButton_);
    actionRow->addWidget(viewResultsButton_);
    rootLayout->addLayout(actionRow);

    auto* modelGroup = new QGroupBox(tr("模型信息"));
    auto* modelForm = new QFormLayout(modelGroup);
    modelPathLabel_ = new QLabel(tr("未加载"));
    modelPathLabel_->setWordWrap(true);
    modelWidthLabel_ = new QLabel(QStringLiteral("-"));
    modelHeightLabel_ = new QLabel(QStringLiteral("-"));
    modelForm->addRow(tr("模型文件"), modelPathLabel_);
    modelForm->addRow(tr("推理宽度"), modelWidthLabel_);
    modelForm->addRow(tr("推理高度"), modelHeightLabel_);
    auto* modelHint = new QLabel(tr("分辨率在加载模型窗口中设置，加载后此处只读显示（须为 32 的倍数）"));
    modelHint->setWordWrap(true);
    modelForm->addRow(QString(), modelHint);
    rootLayout->addWidget(modelGroup);

    auto* paramGroup = new QGroupBox(tr("推理参数"));
    auto* paramForm = new QFormLayout(paramGroup);
    confSpin_ = new QDoubleSpinBox;
    confSpin_->setRange(0.01, 1.0);
    confSpin_->setSingleStep(0.05);
    confSpin_->setValue(0.25);
    iouSpin_ = new QDoubleSpinBox;
    iouSpin_->setRange(0.01, 1.0);
    iouSpin_->setSingleStep(0.05);
    iouSpin_->setValue(0.45);
    paramForm->addRow(tr("置信度"), confSpin_);
    paramForm->addRow(tr("IoU"), iouSpin_);
    rootLayout->addWidget(paramGroup);

    auto* depthGroup = new QGroupBox(tr("深度反投影"));
    auto* depthForm = new QFormLayout(depthGroup);
    fxEdit_ = createIntrinsicsEdit();
    fyEdit_ = createIntrinsicsEdit();
    cxEdit_ = createIntrinsicsEdit();
    cyEdit_ = createIntrinsicsEdit();
    setEditDouble(fxEdit_, 800);
    setEditDouble(fyEdit_, 800);
    setEditDouble(cxEdit_, 320);
    setEditDouble(cyEdit_, 240);
    depthForm->addRow(tr("fx"), fxEdit_);
    depthForm->addRow(tr("fy"), fyEdit_);
    depthForm->addRow(tr("cx"), cxEdit_);
    depthForm->addRow(tr("cy"), cyEdit_);
    depthScaleEdit_ = createIntrinsicsEdit();
    setEditDouble(depthScaleEdit_, 0.001);
    depthForm->addRow(tr("深度缩放 (米/原始值)"), depthScaleEdit_);
    depthHintLabel_ = new QLabel(tr("内参须与 RGB/深度拍摄相机一致；选择深度图后将自动识别格式并建议 depthScale。"));
    depthHintLabel_->setWordWrap(true);
    depthForm->addRow(QString(), depthHintLabel_);
    rootLayout->addWidget(depthGroup);

    statusLabel_ = new QLabel(tr("请先选择图片或加载模型"));
    statusLabel_->setWordWrap(true);
    rootLayout->addWidget(statusLabel_);

    connect(singleModePageButton_, &QPushButton::clicked, this, [this]() {
        showPanelPage(0);
    });
    connect(multiModePageButton_, &QPushButton::clicked, this, [this]() {
        showPanelPage(1);
    });
    connect(selectImageButton_, &QPushButton::clicked, this, &RobotYoloSegPanelWidget::onSelectImage);
    connect(selectDepthButton_, &QPushButton::clicked, this, &RobotYoloSegPanelWidget::onSelectDepth);
    connect(selectFolderButton_, &QPushButton::clicked, this, &RobotYoloSegPanelWidget::onSelectFolder);
    connect(recordPoseButton_, &QPushButton::clicked, this, [this]() {
        Q_EMIT recordFlangePoseRequested();
    });
    connect(mergeCloudButton_, &QPushButton::clicked, this, [this]() {
        Q_EMIT mergeWorkpieceCloudRequested();
    });
    connect(voxelCheck_, &QCheckBox::toggled, voxelSpin_, &QWidget::setEnabled);
    connect(loadModelButton_, &QPushButton::clicked, this, &RobotYoloSegPanelWidget::onLoadModel);
    connect(inferButton_, &QPushButton::clicked, this, &RobotYoloSegPanelWidget::onInfer);
    connect(viewResultsButton_, &QPushButton::clicked, this, &RobotYoloSegPanelWidget::onViewDetectionResults);

    const auto intrinsicsEdited = &QLineEdit::editingFinished;
    connect(fxEdit_, intrinsicsEdited, this, &RobotYoloSegPanelWidget::onProjectionSettingsEdited);
    connect(fyEdit_, intrinsicsEdited, this, &RobotYoloSegPanelWidget::onProjectionSettingsEdited);
    connect(cxEdit_, intrinsicsEdited, this, &RobotYoloSegPanelWidget::onProjectionSettingsEdited);
    connect(cyEdit_, intrinsicsEdited, this, &RobotYoloSegPanelWidget::onProjectionSettingsEdited);
    connect(depthScaleEdit_, intrinsicsEdited, this, &RobotYoloSegPanelWidget::onProjectionSettingsEdited);

    RobotYoloUiSettings savedSettings;
    if (RobotYoloSettingsStore::load(savedSettings))
    {
        applyUiSettings(savedSettings.intrinsics, savedSettings.depthScale);
    }

    RobotInputEditHelper::installForWidgetTree(this);
    showPanelPage(0);
}

void RobotYoloSegPanelWidget::showPanelPage(int pageIndex)
{
    if (!panelStack_)
    {
        return;
    }

    pageIndex = qBound(0, pageIndex, panelStack_->count() - 1);
    panelStack_->setCurrentIndex(pageIndex);

    const InputMode newMode = pageIndex == 0 ? InputMode::Single : InputMode::MultiFolder;
    if (inputMode_ != newMode)
    {
        if (newMode == InputMode::Single)
        {
            clearMultiInputState();
        }
        else
        {
            clearSingleInputState();
        }
        inputMode_ = newMode;
        clearDetectionResults();
        Q_EMIT inputModeChanged(inputMode_);
    }

    if (singleModePageButton_)
    {
        singleModePageButton_->setChecked(pageIndex == 0);
    }
    if (multiModePageButton_)
    {
        multiModePageButton_->setChecked(pageIndex == 1);
    }

    refreshActionButtons();
    if (pageIndex == 0)
    {
        if (selectedImagePath_.isEmpty())
        {
            setStatusText(tr("请选择 RGB 图片与可选的深度图"));
        }
    }
    else if (selectedFolderPath_.isEmpty())
    {
        setStatusText(tr("请选择包含 RGB/深度图的文件夹"));
    }
}

void RobotYoloSegPanelWidget::clearSingleInputState()
{
    selectedImagePath_.clear();
    selectedDepthPath_.clear();
    if (imagePathLabel_)
    {
        imagePathLabel_->setText(tr("未选择图片"));
        imagePathLabel_->setToolTip(QString());
    }
    if (imageFormatLabel_)
    {
        imageFormatLabel_->clear();
    }
    if (depthPathLabel_)
    {
        depthPathLabel_->setText(tr("未选择深度图（推理后将仅显示 2D 分割）"));
        depthPathLabel_->setToolTip(QString());
    }
    clearDepthFormatDisplay();
    if (imageResolutionLabel_)
    {
        imageResolutionLabel_->setText(tr("图片分辨率: -"));
    }
}

void RobotYoloSegPanelWidget::clearMultiInputState()
{
    selectedFolderPath_.clear();
    folderRgbCount_ = 0;
    folderPairedCount_ = 0;
    if (folderPathLabel_)
    {
        folderPathLabel_->setText(tr("未选择文件夹"));
        folderPathLabel_->setToolTip(QString());
    }
    if (folderPairCountLabel_)
    {
        folderPairCountLabel_->setText(tr("RGB/深度配对: -"));
    }
    if (poseBindingLabel_)
    {
        poseBindingLabel_->setText(tr("末端位姿: -"));
    }
}

void RobotYoloSegPanelWidget::restoreInputMode(InputMode mode)
{
    inputMode_ = mode;
    const int pageIndex = mode == InputMode::MultiFolder ? 1 : 0;
    if (panelStack_)
    {
        panelStack_->setCurrentIndex(pageIndex);
    }
    if (singleModePageButton_)
    {
        singleModePageButton_->setChecked(pageIndex == 0);
    }
    if (multiModePageButton_)
    {
        multiModePageButton_->setChecked(pageIndex == 1);
    }
    refreshActionButtons();
}

void RobotYoloSegPanelWidget::setFolderScanResult(const QString& folderPath, int rgbCount, int pairedCount)
{
    selectedFolderPath_ = folderPath;
    folderRgbCount_ = rgbCount;
    folderPairedCount_ = pairedCount;

    if (folderPathLabel_)
    {
        folderPathLabel_->setText(tr("文件夹: %1").arg(QDir(folderPath).dirName()));
        folderPathLabel_->setToolTip(folderPath);
    }
    if (folderPairCountLabel_)
    {
        folderPairCountLabel_->setText(
            tr("RGB 图 %1 张，成功配对深度 %2 张").arg(rgbCount).arg(pairedCount));
    }
    refreshActionButtons();
}

void RobotYoloSegPanelWidget::setPoseBindingSummary(int boundCount, int totalCount)
{
    if (!poseBindingLabel_)
    {
        return;
    }

    if (totalCount <= 0)
    {
        poseBindingLabel_->setText(tr("末端位姿: -"));
        return;
    }

    poseBindingLabel_->setText(tr("末端位姿: %1 / %2 张已记录").arg(boundCount).arg(totalCount));
}

bool RobotYoloSegPanelWidget::voxelDownsampleEnabled() const
{
    return voxelCheck_ && voxelCheck_->isChecked();
}

double RobotYoloSegPanelWidget::voxelLeafSizeMm() const
{
    return voxelSpin_ ? voxelSpin_->value() : 5.0;
}

bool RobotYoloSegPanelWidget::setSelectedDepthPath(const QString& filePath)
{
    if (filePath.isEmpty())
    {
        selectedDepthPath_.clear();
        if (depthPathLabel_)
        {
            depthPathLabel_->setText(tr("未选择深度图（推理后将仅显示 2D 分割）"));
            depthPathLabel_->setToolTip(QString());
        }
        clearDepthFormatDisplay();
        return true;
    }
    return applySelectedDepth(filePath);
}

QLineEdit* RobotYoloSegPanelWidget::createIntrinsicsEdit()
{
    auto* edit = new QLineEdit;
    edit->setAlignment(Qt::AlignRight);
    edit->setClearButtonEnabled(false);
    return edit;
}

double RobotYoloSegPanelWidget::readEditDouble(const QLineEdit* edit, double fallback)
{
    if (!edit)
    {
        return fallback;
    }

    bool ok = false;
    const QString text = edit->text().trimmed();
    const double value = text.toDouble(&ok);
    return ok ? value : fallback;
}

void RobotYoloSegPanelWidget::setEditDouble(QLineEdit* edit, double value)
{
    if (!edit)
    {
        return;
    }

    edit->setText(QString::number(value, 'g', 17));
}

RobotYoloSegParams RobotYoloSegPanelWidget::currentParams() const
{
    RobotYoloSegParams params;
    params.confThreshold = static_cast<float>(confSpin_->value());
    params.iouThreshold = static_cast<float>(iouSpin_->value());
    return params;
}

double RobotYoloSegPanelWidget::depthScale() const
{
    return readEditDouble(depthScaleEdit_, 0.001);
}

RobotCameraIntrinsics RobotYoloSegPanelWidget::currentCameraIntrinsics() const
{
    RobotCameraIntrinsics intrinsics;
    if (fxEdit_) intrinsics.fx = readEditDouble(fxEdit_, intrinsics.fx);
    if (fyEdit_) intrinsics.fy = readEditDouble(fyEdit_, intrinsics.fy);
    if (cxEdit_) intrinsics.cx = readEditDouble(cxEdit_, intrinsics.cx);
    if (cyEdit_) intrinsics.cy = readEditDouble(cyEdit_, intrinsics.cy);
    return intrinsics;
}

void RobotYoloSegPanelWidget::applyUiSettings(
    const RobotCameraIntrinsics& intrinsics,
    double depthScale)
{
    loadingProjectionSettings_ = true;
    setEditDouble(fxEdit_, intrinsics.fx);
    setEditDouble(fyEdit_, intrinsics.fy);
    setEditDouble(cxEdit_, intrinsics.cx);
    setEditDouble(cyEdit_, intrinsics.cy);
    setEditDouble(depthScaleEdit_, depthScale);
    loadingProjectionSettings_ = false;
}

void RobotYoloSegPanelWidget::persistProjectionSettings()
{
    RobotYoloUiSettings settings;
    settings.intrinsics = currentCameraIntrinsics();
    settings.depthScale = depthScale();
    RobotYoloSettingsStore::save(settings);
}

void RobotYoloSegPanelWidget::onProjectionSettingsEdited()
{
    if (loadingProjectionSettings_)
    {
        return;
    }
    persistProjectionSettings();
    Q_EMIT projectionSettingsChanged();
}

void RobotYoloSegPanelWidget::setBusy(bool busy)
{
    busy_ = busy;
    if (singleModePageButton_)
    {
        singleModePageButton_->setEnabled(!busy);
    }
    if (multiModePageButton_)
    {
        multiModePageButton_->setEnabled(!busy);
    }
    if (selectImageButton_)
    {
        selectImageButton_->setEnabled(!busy);
    }
    if (selectDepthButton_)
    {
        selectDepthButton_->setEnabled(!busy);
    }
    if (selectFolderButton_)
    {
        selectFolderButton_->setEnabled(!busy);
    }
    if (recordPoseButton_)
    {
        recordPoseButton_->setEnabled(!busy);
    }
    if (voxelCheck_)
    {
        voxelCheck_->setEnabled(!busy);
    }
    if (voxelSpin_)
    {
        voxelSpin_->setEnabled(!busy && voxelCheck_ && voxelCheck_->isChecked());
    }
    loadModelButton_->setEnabled(!busy);
    confSpin_->setEnabled(!busy);
    iouSpin_->setEnabled(!busy);
    if (depthScaleEdit_)
    {
        depthScaleEdit_->setEnabled(!busy);
    }
    const auto intrinsicsEdits = {fxEdit_, fyEdit_, cxEdit_, cyEdit_};
    for (QLineEdit* edit : intrinsicsEdits)
    {
        if (edit)
        {
            edit->setEnabled(!busy);
        }
    }
    refreshActionButtons();
}

void RobotYoloSegPanelWidget::refreshActionButtons()
{
    updateInferButtonState();
    updateDetectionButton();
    if (mergeCloudButton_)
    {
        mergeCloudButton_->setEnabled(
            !busy_ && inputMode_ == InputMode::MultiFolder && folderPairedCount_ > 0);
    }
}

void RobotYoloSegPanelWidget::setStatusText(const QString& text)
{
    if (statusLabel_)
    {
        statusLabel_->setText(text);
    }
}

void RobotYoloSegPanelWidget::setImageResolutionInfo(int width, int height, const QString& formatNote)
{
    if (imageResolutionLabel_)
    {
        imageResolutionLabel_->setText(tr("图片分辨率: %1 × %2").arg(width).arg(height));
    }
    if (imageFormatLabel_)
    {
        imageFormatLabel_->setText(formatNote);
    }
}

void RobotYoloSegPanelWidget::setModelInfo(const QString& modelPath, int width, int height)
{
    loadedModelPath_ = modelPath;
    modelInputWidth_ = width;
    modelInputHeight_ = height;
    if (modelPathLabel_)
    {
        modelPathLabel_->setText(
            modelPath.isEmpty() ? tr("未加载") : QFileInfo(modelPath).fileName());
        modelPathLabel_->setToolTip(modelPath);
    }
    updateModelResolutionLabels();
}

void RobotYoloSegPanelWidget::updateModelResolutionLabels()
{
    if (modelWidthLabel_)
    {
        modelWidthLabel_->setText(modelInputWidth_ > 0 ? QString::number(modelInputWidth_) : QStringLiteral("-"));
    }
    if (modelHeightLabel_)
    {
        modelHeightLabel_->setText(modelInputHeight_ > 0 ? QString::number(modelInputHeight_) : QStringLiteral("-"));
    }
}

void RobotYoloSegPanelWidget::setModelLoaded(bool loaded)
{
    modelLoaded_ = loaded;
    updateInferButtonState();
}

void RobotYoloSegPanelWidget::syncModelPreparedState(bool prepared)
{
    setModelLoaded(prepared);
}

void RobotYoloSegPanelWidget::updateInferButtonState()
{
    if (!inferButton_)
    {
        return;
    }

    bool ready = false;
    if (inputMode_ == InputMode::Single)
    {
        ready = !selectedImagePath_.isEmpty();
    }
    else
    {
        ready = folderPairedCount_ > 0;
    }
    inferButton_->setEnabled(!busy_ && ready && modelLoaded_);
}

void RobotYoloSegPanelWidget::setInferenceResult(
    const RobotYoloSegResult& result,
    const QString& imagePath)
{
    selectedImagePath_ = imagePath;
    if (inputMode_ == InputMode::Single && imagePathLabel_)
    {
        imagePathLabel_->setText(tr("图片: %1").arg(QFileInfo(imagePath).fileName()));
        imagePathLabel_->setToolTip(imagePath);
    }
    inferenceCompleted_ = true;
    updateDetectionSummary(
        static_cast<int>(result.detections.size()),
        static_cast<int>(result.detections.size()));
}

void RobotYoloSegPanelWidget::updateDetectionSummary(int activeCount, int totalCount)
{
    detectionActiveCount_ = activeCount;
    detectionTotalCount_ = totalCount >= 0 ? totalCount : activeCount;
    inferenceCompleted_ = true;
    refreshActionButtons();
}

void RobotYoloSegPanelWidget::clearDetectionResults()
{
    detectionActiveCount_ = 0;
    detectionTotalCount_ = 0;
    inferenceCompleted_ = false;
    refreshActionButtons();
}

void RobotYoloSegPanelWidget::updateDetectionButton()
{
    if (!viewResultsButton_)
    {
        return;
    }

    if (!inferenceCompleted_)
    {
        viewResultsButton_->setText(tr("查看检测结果"));
        viewResultsButton_->setEnabled(false);
        return;
    }

    if (detectionTotalCount_ <= 0)
    {
        viewResultsButton_->setText(tr("查看检测结果 (0)"));
    }
    else if (detectionActiveCount_ < detectionTotalCount_)
    {
        viewResultsButton_->setText(
            tr("查看检测结果 (%1/%2)").arg(detectionActiveCount_).arg(detectionTotalCount_));
    }
    else
    {
        viewResultsButton_->setText(tr("查看检测结果 (%1)").arg(detectionActiveCount_));
    }
    viewResultsButton_->setEnabled(!busy_);
}

void RobotYoloSegPanelWidget::onViewDetectionResults()
{
    if (inferenceCompleted_)
    {
        Q_EMIT viewDetectionResultsRequested();
    }
}

void RobotYoloSegPanelWidget::onSelectImage()
{
    const QString filePath = QFileDialog::getOpenFileName(
        this,
        tr("选择图片"),
        imageBrowseStartPath(),
        RobotColorImageLoader::openFileDialogFilter());
    if (filePath.isEmpty())
    {
        return;
    }
    applySelectedImage(filePath);
}

void RobotYoloSegPanelWidget::onSelectFolder()
{
    const QString folderPath = QFileDialog::getExistingDirectory(
        this,
        tr("选择 RGB/深度图文件夹"),
        folderBrowseStartPath());
    if (folderPath.isEmpty())
    {
        return;
    }

    selectedFolderPath_ = folderPath;
    folderRgbCount_ = 0;
    folderPairedCount_ = 0;
    clearDetectionResults();
    updateInferButtonState();
    Q_EMIT folderSelected(folderPath);
}

QString RobotYoloSegPanelWidget::imageBrowseStartPath() const
{
    if (!selectedImagePath_.isEmpty() && QFileInfo::exists(selectedImagePath_))
    {
        return selectedImagePath_;
    }
    const QString defaultRgb = RobotAppPaths::defaultYoloRgbImagePath();
    if (QFileInfo::exists(defaultRgb))
    {
        return defaultRgb;
    }
    const QString testDir = RobotAppPaths::yoloTestResourceDir();
    if (QDir(testDir).exists())
    {
        return testDir;
    }
    return QString();
}

QString RobotYoloSegPanelWidget::depthBrowseStartPath() const
{
    if (!selectedDepthPath_.isEmpty() && QFileInfo::exists(selectedDepthPath_))
    {
        return selectedDepthPath_;
    }
    const QString defaultDepth = RobotAppPaths::defaultYoloDepthImagePath();
    if (QFileInfo::exists(defaultDepth))
    {
        return defaultDepth;
    }
    const QString testDir = RobotAppPaths::yoloTestResourceDir();
    if (QDir(testDir).exists())
    {
        return testDir;
    }
    return QString();
}

QString RobotYoloSegPanelWidget::folderBrowseStartPath() const
{
    if (!selectedFolderPath_.isEmpty() && QDir(selectedFolderPath_).exists())
    {
        return selectedFolderPath_;
    }
    const QString testDir = RobotAppPaths::yoloTestResourceDir();
    if (QDir(testDir).exists())
    {
        return testDir;
    }
    return QString();
}

bool RobotYoloSegPanelWidget::applySelectedImage(const QString& filePath)
{
    if (filePath.isEmpty() || !QFileInfo::exists(filePath))
    {
        return false;
    }

    selectedImagePath_ = filePath;
    imagePathLabel_->setText(tr("图片: %1").arg(QFileInfo(filePath).fileName()));
    imagePathLabel_->setToolTip(filePath);
    clearDetectionResults();
    updateInferButtonState();
    if (modelLoaded_)
    {
        setStatusText(tr("已选择图片，模型已加载，可直接点击「推理」"));
    }
    else
    {
        setStatusText(tr("已选择图片，请先「选择模型并加载」"));
    }
    Q_EMIT imageSelected(filePath);
    return true;
}

void RobotYoloSegPanelWidget::clearDepthFormatDisplay()
{
    if (depthFormatLabel_)
    {
        depthFormatLabel_->clear();
    }
    if (depthHintLabel_)
    {
        depthHintLabel_->setText(
            tr("内参须与 RGB/深度拍摄相机一致；选择深度图后将自动识别格式并建议 depthScale。"));
        depthHintLabel_->setStyleSheet(QString());
    }
}

void RobotYoloSegPanelWidget::updateDepthFormatDisplay(const RobotDepthImageInfo& info)
{
    if (depthPathLabel_ && !selectedDepthPath_.isEmpty())
    {
        depthPathLabel_->setText(
            tr("深度图: %1 (%2×%3)")
                .arg(QFileInfo(selectedDepthPath_).fileName())
                .arg(info.width)
                .arg(info.height));
        depthPathLabel_->setToolTip(selectedDepthPath_);
    }

    if (!depthFormatLabel_)
    {
        return;
    }

    if (!info.valid)
    {
        QString text = info.errorMessage;
        if (info.width > 0 && info.height > 0)
        {
            text = tr("格式：%1 (%2×%3) | %4")
                .arg(info.fileFormat.isEmpty() ? tr("未知") : info.fileFormat)
                .arg(info.width)
                .arg(info.height)
                .arg(info.errorMessage);
            if (!info.loadNote.isEmpty())
            {
                text += tr("\n加载说明：%1").arg(info.loadNote);
            }
        }
        depthFormatLabel_->setText(text);
        depthFormatLabel_->setStyleSheet(QStringLiteral("color: #c0392b;"));
        if (depthHintLabel_)
        {
            depthHintLabel_->setText(
                tr("内参须与 RGB/深度拍摄相机一致；当前深度图无法识别，请检查文件。"));
        }
        return;
    }

    const double validRatio = info.sampledPixelCount > 0
        ? 100.0 * static_cast<double>(info.validPixelCount) / static_cast<double>(info.sampledPixelCount)
        : 0.0;

    QString formatText = tr(
        "格式：%1 | 推测单位：%2 | 有效采样 %3% | raw [%4, %5] 中位 %6")
        .arg(info.fileFormat.isEmpty() ? tr("未知") : info.fileFormat)
        .arg(info.likelyUnit)
        .arg(validRatio, 0, 'f', 1)
        .arg(info.rawMin, 0, 'g', 6)
        .arg(info.rawMax, 0, 'g', 6)
        .arg(info.rawMedian, 0, 'g', 6);
    if (!info.loadNote.isEmpty())
    {
        formatText += tr("\n加载说明：%1").arg(info.loadNote);
    }
    depthFormatLabel_->setText(formatText);
    depthFormatLabel_->setStyleSheet(QStringLiteral("color: #2c3e50;"));

    if (depthHintLabel_)
    {
        depthHintLabel_->setText(tr("内参须与 RGB/深度拍摄相机一致。%1").arg(info.usageHint));
        depthHintLabel_->setStyleSheet(QStringLiteral("color: #1565c0;"));
    }

    loadingProjectionSettings_ = true;
    setEditDouble(depthScaleEdit_, info.suggestedDepthScale);
    loadingProjectionSettings_ = false;
    persistProjectionSettings();
}

void RobotYoloSegPanelWidget::onSelectDepth()
{
    const QString filePath = QFileDialog::getOpenFileName(
        this,
        tr("选择深度图"),
        depthBrowseStartPath(),
        tr("深度图 (*.png *.jpg *.jpeg *.tif *.tiff *.exr *.bmp);;"
           "JPEG (*.jpg *.jpeg);;"
           "PNG/TIF (*.png *.tif *.tiff);;"
           "所有文件 (*.*)"));
    if (filePath.isEmpty())
    {
        return;
    }
    applySelectedDepth(filePath);
}

bool RobotYoloSegPanelWidget::applySelectedDepth(const QString& filePath)
{
    if (filePath.isEmpty() || !QFileInfo::exists(filePath))
    {
        return false;
    }

    selectedDepthPath_ = filePath;

    RobotDepthImageInfo depthInfo;
    if (!RobotDepthPointCloudBuilder::analyzeDepthImageFile(filePath, depthInfo))
    {
        if (depthPathLabel_)
        {
            depthPathLabel_->setText(
                tr("深度图: %1（加载失败）").arg(QFileInfo(filePath).fileName()));
            depthPathLabel_->setToolTip(filePath);
        }
        updateDepthFormatDisplay(depthInfo);
        setStatusText(depthInfo.errorMessage.isEmpty()
            ? tr("深度图加载失败")
            : depthInfo.errorMessage);
        return false;
    }

    updateDepthFormatDisplay(depthInfo);
    if (depthInfo.valid)
    {
        setStatusText(tr("已选择深度图（%1×%2），建议 depthScale=%3，推理后将生成彩色点云")
            .arg(depthInfo.width)
            .arg(depthInfo.height)
            .arg(depthInfo.suggestedDepthScale, 0, 'g', 6));
    }
    else
    {
        setStatusText(depthInfo.errorMessage.isEmpty()
            ? tr("深度图已选择，但格式识别失败")
            : depthInfo.errorMessage);
    }
    return depthInfo.valid;
}

void RobotYoloSegPanelWidget::applyDefaultSampleImagesIfAvailable()
{
    const QString rgbPath = RobotAppPaths::defaultYoloRgbImagePath();
    const QString depthPath = RobotAppPaths::defaultYoloDepthImagePath();
    if (QFileInfo::exists(rgbPath))
    {
        applySelectedImage(rgbPath);
    }
    if (QFileInfo::exists(depthPath))
    {
        applySelectedDepth(depthPath);
    }
}

void RobotYoloSegPanelWidget::onLoadModel()
{
    Q_EMIT loadModelRequested();
}

void RobotYoloSegPanelWidget::onInfer()
{
    if (!modelLoaded_)
    {
        return;
    }
    if (inputMode_ == InputMode::Single && selectedImagePath_.isEmpty())
    {
        return;
    }
    if (inputMode_ == InputMode::MultiFolder && folderPairedCount_ <= 0)
    {
        return;
    }
    Q_EMIT inferRequested();
}
