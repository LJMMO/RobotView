#include "ui/RobotYoloLoadModelDialog.h"

#include "vision/RobotYoloSegEngine.h"

#include <QDir>
#include <QDialogButtonBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPushButton>
#include <QSpinBox>
#include <QVBoxLayout>

namespace
{
    constexpr int kModelResolutionMin = 32;
    constexpr int kModelResolutionMax = 8192;
    constexpr int kModelResolutionStep = 32;

    void configureModelResolutionSpin(QSpinBox* spin)
    {
        spin->setRange(kModelResolutionMin, kModelResolutionMax);
        spin->setSingleStep(kModelResolutionStep);
        spin->setValue(640);
        spin->setAccelerated(true);
        spin->setKeyboardTracking(false);
    }
}

RobotYoloLoadModelDialog::RobotYoloLoadModelDialog(QWidget* parent)
    : QDialog(parent)
{
    setupUi();
}

void RobotYoloLoadModelDialog::setupUi()
{
    setWindowTitle(tr("加载 YOLO 模型"));
    resize(520, 220);

    auto* layout = new QVBoxLayout(this);

    auto* hint = new QLabel(tr("选择 ONNX 模型文件，确认推理分辨率（须为 32 的倍数）后加载。"));
    hint->setWordWrap(true);
    layout->addWidget(hint);

    auto* form = new QFormLayout;

    auto* pathRow = new QHBoxLayout;
    modelPathEdit_ = new QLineEdit;
    browseButton_ = new QPushButton(tr("浏览…"));
    pathRow->addWidget(modelPathEdit_, 1);
    pathRow->addWidget(browseButton_);
    form->addRow(tr("模型文件"), pathRow);

    modelWidthSpin_ = new QSpinBox;
    modelHeightSpin_ = new QSpinBox;
    configureModelResolutionSpin(modelWidthSpin_);
    configureModelResolutionSpin(modelHeightSpin_);
    form->addRow(tr("宽度"), modelWidthSpin_);
    form->addRow(tr("高度"), modelHeightSpin_);

    auto* resolutionHint = new QLabel(tr("默认读取 ONNX 训练尺寸，可手动调整，须为 32 的倍数"));
    resolutionHint->setWordWrap(true);
    form->addRow(QString(), resolutionHint);

    layout->addLayout(form);

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    connect(buttons, &QDialogButtonBox::accepted, this, [this]() {
        snapResolutionSpin(modelWidthSpin_);
        snapResolutionSpin(modelHeightSpin_);
        if (modelPath().isEmpty())
        {
            QMessageBox::warning(this, tr("加载 YOLO 模型"), tr("请先选择 ONNX 模型文件"));
            return;
        }
        accept();
    });
    connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
    layout->addWidget(buttons);

    connect(browseButton_, &QPushButton::clicked, this, &RobotYoloLoadModelDialog::onBrowseModel);
    connect(modelWidthSpin_, &QSpinBox::editingFinished, this, [this]() {
        snapResolutionSpin(modelWidthSpin_);
    });
    connect(modelHeightSpin_, &QSpinBox::editingFinished, this, [this]() {
        snapResolutionSpin(modelHeightSpin_);
    });
}

QString RobotYoloLoadModelDialog::modelPath() const
{
    return modelPathEdit_ ? modelPathEdit_->text().trimmed() : QString();
}

int RobotYoloLoadModelDialog::inputWidth() const
{
    return modelWidthSpin_ ? modelWidthSpin_->value() : 640;
}

int RobotYoloLoadModelDialog::inputHeight() const
{
    return modelHeightSpin_ ? modelHeightSpin_->value() : 640;
}

void RobotYoloLoadModelDialog::setModelPath(const QString& path)
{
    if (modelPathEdit_)
    {
        modelPathEdit_->setText(path);
    }
}

void RobotYoloLoadModelDialog::setDefaultBrowseDirectory(const QString& directory)
{
    defaultBrowseDirectory_ = directory;
}

void RobotYoloLoadModelDialog::setResolution(int width, int height)
{
    if (modelWidthSpin_)
    {
        modelWidthSpin_->blockSignals(true);
        modelWidthSpin_->setValue(RobotYoloSegEngine::alignToStride(width));
        modelWidthSpin_->blockSignals(false);
    }
    if (modelHeightSpin_)
    {
        modelHeightSpin_->blockSignals(true);
        modelHeightSpin_->setValue(RobotYoloSegEngine::alignToStride(height));
        modelHeightSpin_->blockSignals(false);
    }
}

void RobotYoloLoadModelDialog::setResolutionError(const QString& message)
{
    if (!message.isEmpty())
    {
        setWindowTitle(tr("加载 YOLO 模型 - %1").arg(message));
    }
}

void RobotYoloLoadModelDialog::onBrowseModel()
{
    QString initialDirectory = defaultBrowseDirectory_;
    if (!modelPath().isEmpty())
    {
        initialDirectory = QFileInfo(modelPath()).absolutePath();
    }
    else if (initialDirectory.isEmpty())
    {
        initialDirectory = QDir::homePath();
    }

    const QString filePath = QFileDialog::getOpenFileName(
        this,
        tr("选择 ONNX 模型"),
        initialDirectory,
        tr("ONNX 模型 (*.onnx);;所有文件 (*.*)"));
    if (filePath.isEmpty())
    {
        return;
    }

    setModelPath(filePath);
    Q_EMIT modelPathChanged(filePath);
}

void RobotYoloLoadModelDialog::snapResolutionSpin(QSpinBox* spin)
{
    if (!spin)
    {
        return;
    }

    const int aligned = RobotYoloSegEngine::alignToStride(spin->value());
    if (spin->value() != aligned)
    {
        spin->setValue(aligned);
    }
}
