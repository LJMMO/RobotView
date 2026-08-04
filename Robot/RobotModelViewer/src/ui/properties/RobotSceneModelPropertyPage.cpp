#include "ui/properties/RobotSceneModelPropertyPage.h"

#include "ui/properties/RobotPropertyFormUtils.h"

#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QLabel>
#include <QVBoxLayout>

using namespace RobotPropertyFormUtils;

RobotSceneModelPropertyPage::RobotSceneModelPropertyPage(QWidget* parent)
    : RobotPropertyPage(parent)
{
    setupCommonUi();
}

void RobotSceneModelPropertyPage::setupCommonUi()
{
    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(0, 0, 0, 0);
    root->setSpacing(0);

    auto* formHost = new QWidget(this);
    form_ = new QFormLayout(formHost);
    form_->setContentsMargins(0, 0, 0, 0);
    form_->setSpacing(10);
    form_->setLabelAlignment(Qt::AlignLeft | Qt::AlignTop);
    form_->setFormAlignment(Qt::AlignLeft | Qt::AlignTop);

    nameValue_ = createValueLabel(formHost);
    kindValue_ = createValueLabel(formHost);
    sourcePathValue_ = createValueLabel(formHost);
    positionXSpin_ = createPositionSpin(formHost);
    positionYSpin_ = createPositionSpin(formHost);
    positionZSpin_ = createPositionSpin(formHost);
    rotationXSpin_ = createRotationSpin(formHost);
    rotationYSpin_ = createRotationSpin(formHost);
    rotationZSpin_ = createRotationSpin(formHost);

    form_->addRow(createFieldLabel(tr("模型名称"), formHost), nameValue_);
    form_->addRow(createFieldLabel(tr("模型类型"), formHost), kindValue_);
    form_->addRow(createFieldLabel(tr("源文件"), formHost), sourcePathValue_);
    form_->addRow(createFieldLabel(tr("位置 X"), formHost), positionXSpin_);
    form_->addRow(createFieldLabel(tr("位置 Y"), formHost), positionYSpin_);
    form_->addRow(createFieldLabel(tr("位置 Z"), formHost), positionZSpin_);
    form_->addRow(createFieldLabel(tr("旋转 Rx"), formHost), rotationXSpin_);
    form_->addRow(createFieldLabel(tr("旋转 Ry"), formHost), rotationYSpin_);
    form_->addRow(createFieldLabel(tr("旋转 Rz"), formHost), rotationZSpin_);

    const auto spinChanged = QOverload<double>::of(&QDoubleSpinBox::valueChanged);
    connect(positionXSpin_, spinChanged, this, &RobotSceneModelPropertyPage::onPositionSpinChanged);
    connect(positionYSpin_, spinChanged, this, &RobotSceneModelPropertyPage::onPositionSpinChanged);
    connect(positionZSpin_, spinChanged, this, &RobotSceneModelPropertyPage::onPositionSpinChanged);
    connect(rotationXSpin_, spinChanged, this, &RobotSceneModelPropertyPage::onRotationSpinChanged);
    connect(rotationYSpin_, spinChanged, this, &RobotSceneModelPropertyPage::onRotationSpinChanged);
    connect(rotationZSpin_, spinChanged, this, &RobotSceneModelPropertyPage::onRotationSpinChanged);

    root->addWidget(formHost);
    root->addStretch();
}

void RobotSceneModelPropertyPage::finalizeSpecializedUi()
{
    if (form_)
    {
        appendSpecializedRows(form_);
    }
}

void RobotSceneModelPropertyPage::load(const RobotOsgModelInfo& info)
{
    setFieldValue(nameValue_, info.name);
    setFieldValue(kindValue_, robotOsgModelKindLabel(info.kind));
    setFieldValue(sourcePathValue_, info.sourcePath);
    setPositionSpinValues(info.positionX, info.positionY, info.positionZ);
    setRotationSpinValues(info.rotationX, info.rotationY, info.rotationZ);
    loadSpecializedFields(info);
}

void RobotSceneModelPropertyPage::updateTransform(const RobotOsgModelInfo& info)
{
    if (!info.isValid() || !isVisible())
    {
        return;
    }
    setPositionSpinValues(info.positionX, info.positionY, info.positionZ);
    setRotationSpinValues(info.rotationX, info.rotationY, info.rotationZ);
}

void RobotSceneModelPropertyPage::clear()
{
    setFieldValue(nameValue_, QString());
    setFieldValue(kindValue_, QString());
    setFieldValue(sourcePathValue_, QString());
    setPositionSpinValues(0.0, 0.0, 0.0);
    setRotationSpinValues(0.0, 0.0, 0.0);
    clearSpecializedFields();
}

void RobotSceneModelPropertyPage::onPositionSpinChanged(double)
{
    if (loadingTransformUi_ || !isVisible())
    {
        return;
    }
    Q_EMIT positionEdited(positionXSpin_->value(), positionYSpin_->value(), positionZSpin_->value());
}

void RobotSceneModelPropertyPage::onRotationSpinChanged(double)
{
    if (loadingTransformUi_ || !isVisible())
    {
        return;
    }
    Q_EMIT rotationEdited(rotationXSpin_->value(), rotationYSpin_->value(), rotationZSpin_->value());
}

void RobotSceneModelPropertyPage::setPositionSpinValues(double x, double y, double z)
{
    loadingTransformUi_ = true;
    positionXSpin_->setValue(x);
    positionYSpin_->setValue(y);
    positionZSpin_->setValue(z);
    loadingTransformUi_ = false;
}

void RobotSceneModelPropertyPage::setRotationSpinValues(double x, double y, double z)
{
    loadingTransformUi_ = true;
    rotationXSpin_->setValue(x);
    rotationYSpin_->setValue(y);
    rotationZSpin_->setValue(z);
    loadingTransformUi_ = false;
}

RobotCadModelPropertyPage::RobotCadModelPropertyPage(QWidget* parent)
    : RobotSceneModelPropertyPage(parent)
{
    finalizeSpecializedUi();
}

QString RobotCadModelPropertyPage::title() const
{
    return tr("模型属性");
}

void RobotCadModelPropertyPage::appendSpecializedRows(QFormLayout* form)
{
    auto* host = form->parentWidget() ? form->parentWidget() : this;
    boundsValue_ = createValueLabel(host);
    vertexCountValue_ = createValueLabel(host);
    triangleCountValue_ = createValueLabel(host);
    form->addRow(createFieldLabel(tr("包围盒"), host), boundsValue_);
    form->addRow(createFieldLabel(tr("顶点数"), host), vertexCountValue_);
    form->addRow(createFieldLabel(tr("三角面数"), host), triangleCountValue_);
}

void RobotCadModelPropertyPage::loadSpecializedFields(const RobotOsgModelInfo& info)
{
    setFieldValue(
        boundsValue_,
        tr("最小: (%1, %2, %3)\n最大: (%4, %5, %6)")
            .arg(info.boundsMinX, 0, 'f', 3)
            .arg(info.boundsMinY, 0, 'f', 3)
            .arg(info.boundsMinZ, 0, 'f', 3)
            .arg(info.boundsMaxX, 0, 'f', 3)
            .arg(info.boundsMaxY, 0, 'f', 3)
            .arg(info.boundsMaxZ, 0, 'f', 3));
    setCountFieldValue(vertexCountValue_, info.vertexCount);
    setCountFieldValue(triangleCountValue_, info.triangleCount);
}

void RobotCadModelPropertyPage::clearSpecializedFields()
{
    setFieldValue(boundsValue_, QString());
    setCountFieldValue(vertexCountValue_, -1);
    setCountFieldValue(triangleCountValue_, -1);
}

RobotPoseWaypointPropertyPage::RobotPoseWaypointPropertyPage(QWidget* parent)
    : RobotSceneModelPropertyPage(parent)
{
    finalizeSpecializedUi();
}

QString RobotPoseWaypointPropertyPage::title() const
{
    return tr("点位属性");
}
