#include "ui/RobotYoloSegPanelWidget.h"

#include "app/RobotAppPaths.h"
#include "io/RobotYoloSettingsStore.h"
#include "ui/RobotInputEditHelper.h"
#include "vision/RobotDepthImageInfo.h"
#include "vision/RobotDepthPointCloudBuilder.h"
#include "vision/RobotColorImageLoader.h"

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

    auto* imageRow = new QHBoxLayout;
    selectImageButton_ = new QPushButton(tr("选择图片"));
    selectDepthButton_ = new QPushButton(tr("选择深度图"));
    loadModelButton_ = new QPushButton(tr("选择模型并加载"));
    inferButton_ = new QPushButton(tr("推理"));
    inferButton_->setEnabled(false);
    viewResultsButton_ = new QPushButton(tr("查看检测结果"));
    viewResultsButton_->setEnabled(false);
    imageRow->addWidget(selectImageButton_);
    imageRow->addWidget(selectDepthButton_);
    imageRow->addWidget(loadModelButton_);
    imageRow->addWidget(inferButton_);
    imageRow->addWidget(viewResultsButton_);
    rootLayout->addLayout(imageRow);

    imagePathLabel_ = new QLabel(tr("未选择图片"));
    imagePathLabel_->setWordWrap(true);
    rootLayout->addWidget(imagePathLabel_);

    imageFormatLabel_ = new QLabel;
    imageFormatLabel_->setWordWrap(true);
    imageFormatLabel_->setStyleSheet(QStringLiteral("color: #555;"));
    rootLayout->addWidget(imageFormatLabel_);

    depthPathLabel_ = new QLabel(tr("未选择深度图（推理后将仅显示 2D 分割）"));
    depthPathLabel_->setWordWrap(true);
    rootLayout->addWidget(depthPathLabel_);

    depthFormatLabel_ = new QLabel;
    depthFormatLabel_->setWordWrap(true);
    depthFormatLabel_->setStyleSheet(QStringLiteral("color: #555;"));
    rootLayout->addWidget(depthFormatLabel_);

    imageResolutionLabel_ = new QLabel(tr("图片分辨率: -"));
    imageResolutionLabel_->setWordWrap(true);
    rootLayout->addWidget(imageResolutionLabel_);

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

    connect(selectImageButton_, &QPushButton::clicked, this, &RobotYoloSegPanelWidget::onSelectImage);
    connect(selectDepthButton_, &QPushButton::clicked, this, &RobotYoloSegPanelWidget::onSelectDepth);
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
    selectImageButton_->setEnabled(!busy);
    if (selectDepthButton_)
    {
        selectDepthButton_->setEnabled(!busy);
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
    if (inferButton_)
    {
        inferButton_->setEnabled(!busy_ && !selectedImagePath_.isEmpty() && modelLoaded_);
    }
}

void RobotYoloSegPanelWidget::setInferenceResult(
    const RobotYoloSegResult& result,
    const QString& imagePath)
{
    selectedImagePath_ = imagePath;
    imagePathLabel_->setText(QFileInfo(imagePath).fileName());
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
    if (selectedImagePath_.isEmpty() || !modelLoaded_)
    {
        return;
    }
    Q_EMIT inferRequested();
}
