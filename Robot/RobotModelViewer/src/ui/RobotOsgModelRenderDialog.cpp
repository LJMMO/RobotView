#include "ui/RobotOsgModelRenderDialog.h"

#include "app/RobotAppPaths.h"
#include "ui/osg/RobotOsgModelInfo.h"

#include <QColorDialog>
#include <QComboBox>
#include <QDir>
#include <QFileDialog>
#include <QHBoxLayout>
#include <QLabel>
#include <QMessageBox>
#include <QPushButton>
#include <QRadioButton>
#include <QVBoxLayout>

RobotOsgModelRenderDialog::RobotOsgModelRenderDialog(QWidget* parent)
    : QDialog(parent)
    , currentColor_(robotOsgDefaultModelColor())
{
    setWindowTitle(tr("模型渲染"));
    setModal(false);
    resize(420, 320);
    setupUi();
    updateModeWidgets();
}

void RobotOsgModelRenderDialog::setupUi()
{
    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setSpacing(10);

    auto* hintLabel = new QLabel(tr("选择要渲染的模型，然后设置颜色或纹理并应用到整个模型。"));
    hintLabel->setWordWrap(true);
    rootLayout->addWidget(hintLabel);

    auto* modelLayout = new QHBoxLayout;
    modelLayout->addWidget(new QLabel(tr("渲染模型:")));
    modelCombo_ = new QComboBox;
    modelCombo_->setMinimumWidth(220);
    modelLayout->addWidget(modelCombo_, 1);
    rootLayout->addLayout(modelLayout);

    auto* modeLayout = new QHBoxLayout;
    colorModeRadio_ = new QRadioButton(tr("颜色渲染"));
    textureModeRadio_ = new QRadioButton(tr("纹理渲染"));
    colorModeRadio_->setChecked(true);
    modeLayout->addWidget(colorModeRadio_);
    modeLayout->addWidget(textureModeRadio_);
    modeLayout->addStretch();
    rootLayout->addLayout(modeLayout);

    colorButton_ = new QPushButton(tr("选择颜色"));
    rootLayout->addWidget(colorButton_);

    auto* textureLayout = new QHBoxLayout;
    textureBrowseButton_ = new QPushButton(tr("选择纹理..."));
    texturePathLabel_ = new QLabel(tr("未选择纹理"));
    texturePathLabel_->setWordWrap(true);
    textureLayout->addWidget(textureBrowseButton_);
    textureLayout->addWidget(texturePathLabel_, 1);
    rootLayout->addLayout(textureLayout);

    auto* actionLayout = new QHBoxLayout;
    auto* clearButton = new QPushButton(tr("恢复默认"));
    applyButton_ = new QPushButton(tr("应用到模型"));
    applyButton_->setObjectName(QStringLiteral("primaryButton"));
    actionLayout->addWidget(clearButton);
    actionLayout->addStretch();
    actionLayout->addWidget(applyButton_);
    rootLayout->addLayout(actionLayout);

    connect(colorModeRadio_, &QRadioButton::toggled, this, &RobotOsgModelRenderDialog::onModeChanged);
    connect(textureModeRadio_, &QRadioButton::toggled, this, &RobotOsgModelRenderDialog::onModeChanged);
    connect(colorButton_, &QPushButton::clicked, this, &RobotOsgModelRenderDialog::onChooseColor);
    connect(textureBrowseButton_, &QPushButton::clicked, this, &RobotOsgModelRenderDialog::onBrowseTexture);
    connect(applyButton_, &QPushButton::clicked, this, &RobotOsgModelRenderDialog::onApply);
    connect(clearButton, &QPushButton::clicked, this, &RobotOsgModelRenderDialog::onClearRender);
}

void RobotOsgModelRenderDialog::setSceneModels(const QList<RobotOsgModelInfo>& models)
{
    if (!modelCombo_)
    {
        return;
    }

    const QString previousId = selectedModelId();
    modelCombo_->clear();

    for (const RobotOsgModelInfo& model : models)
    {
        const QString label = model.name.isEmpty()
            ? model.sourcePath
            : model.name;
        modelCombo_->addItem(label, model.id);
    }

    if (modelCombo_->count() == 0)
    {
        modelCombo_->addItem(tr("（无可用模型）"), QString());
        modelCombo_->setEnabled(false);
        applyButton_->setEnabled(false);
        return;
    }

    modelCombo_->setEnabled(true);
    applyButton_->setEnabled(true);

    const int restoreIndex = modelCombo_->findData(previousId);
    modelCombo_->setCurrentIndex(restoreIndex >= 0 ? restoreIndex : 0);
}

QString RobotOsgModelRenderDialog::selectedModelId() const
{
    if (!modelCombo_ || modelCombo_->currentIndex() < 0)
    {
        return QString();
    }
    return modelCombo_->currentData().toString();
}

void RobotOsgModelRenderDialog::updateModeWidgets()
{
    const bool colorMode = colorModeRadio_->isChecked();
    colorButton_->setEnabled(colorMode);
    textureBrowseButton_->setEnabled(!colorMode);
    texturePathLabel_->setEnabled(!colorMode);
}

void RobotOsgModelRenderDialog::onBrowseTexture()
{
    QDir textureDir(RobotAppPaths::textureLibraryDir());
    if (!textureDir.exists())
    {
        textureDir.mkpath(QStringLiteral("."));
    }

    const QString path = QFileDialog::getOpenFileName(
        this,
        tr("选择纹理图片"),
        textureDir.absolutePath(),
        tr("图片文件 (*.png *.jpg *.jpeg *.bmp *.tif *.tiff)"));
    if (path.isEmpty())
    {
        return;
    }

    texturePath_ = path;
    texturePathLabel_->setText(path);
}

void RobotOsgModelRenderDialog::onChooseColor()
{
    const QColor color = QColorDialog::getColor(currentColor_, this, tr("选择模型颜色"));
    if (!color.isValid())
    {
        return;
    }

    currentColor_ = color;
    colorButton_->setStyleSheet(QStringLiteral("background-color: %1;").arg(color.name()));
}

void RobotOsgModelRenderDialog::onApply()
{
    const QString modelId = selectedModelId();
    if (modelId.isEmpty())
    {
        QMessageBox::information(this, tr("模型渲染"), tr("请先导入模型，再选择要渲染的目标。"));
        return;
    }

    if (colorModeRadio_->isChecked())
    {
        Q_EMIT applyColorRequested(modelId, currentColor_);
        return;
    }

    if (texturePath_.isEmpty())
    {
        QMessageBox::information(this, tr("模型渲染"), tr("请先选择纹理图片。"));
        return;
    }

    Q_EMIT applyTextureRequested(modelId, texturePath_);
}

void RobotOsgModelRenderDialog::onClearRender()
{
    const QString modelId = selectedModelId();
    if (modelId.isEmpty())
    {
        return;
    }

    Q_EMIT clearRenderRequested(modelId);
}

void RobotOsgModelRenderDialog::onModeChanged()
{
    updateModeWidgets();
}
