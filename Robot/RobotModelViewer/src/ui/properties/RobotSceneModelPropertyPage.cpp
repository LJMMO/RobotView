#include "ui/properties/RobotSceneModelPropertyPage.h"

#include "ui/RobotPropertyPageIds.h"
#include "ui/properties/RobotPropertyPageRegistration.h"
#include "ui/properties/RobotPropertyFormUtils.h"
#include "ui/properties/RobotPropertyPayloadTypes.h"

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

RobotSceneModelPropertyPage::RobotSceneModelPropertyPage(
    const QString& pageId,
    const QString& defaultTitle,
    QWidget* parent)
    : RobotPropertyPage(pageId, defaultTitle, parent)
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

bool RobotSceneModelPropertyPage::load(const RobotPropertyPayload& payload)
{
    RobotOsgModelInfo info;
    if (!payload.tryGet(info))
    {
        return false;
    }
    loadModelInfo(info);
    return true;
}

bool RobotSceneModelPropertyPage::refresh(const RobotPropertyPayload& payload)
{
    RobotOsgModelInfo info;
    if (!payload.tryGet(info) || !info.isValid() || info.id != modelInfo_.id)
    {
        return false;
    }
    if (!isVisible())
    {
        return false;
    }
    setPositionSpinValues(info.positionX, info.positionY, info.positionZ);
    setRotationSpinValues(info.rotationX, info.rotationY, info.rotationZ);
    modelInfo_.positionX = info.positionX;
    modelInfo_.positionY = info.positionY;
    modelInfo_.positionZ = info.positionZ;
    modelInfo_.rotationX = info.rotationX;
    modelInfo_.rotationY = info.rotationY;
    modelInfo_.rotationZ = info.rotationZ;
    return true;
}

void RobotSceneModelPropertyPage::loadModelInfo(const RobotOsgModelInfo& info)
{
    modelInfo_ = info;
    setFieldValue(nameValue_, info.name);
    setFieldValue(kindValue_, robotOsgModelKindLabel(info.kind));
    setFieldValue(sourcePathValue_, info.sourcePath);
    setPositionSpinValues(info.positionX, info.positionY, info.positionZ);
    setRotationSpinValues(info.rotationX, info.rotationY, info.rotationZ);
    loadSpecializedFields(info);
}

void RobotSceneModelPropertyPage::clear()
{
    modelInfo_ = {};
    setFieldValue(nameValue_, QString());
    setFieldValue(kindValue_, QString());
    setFieldValue(sourcePathValue_, QString());
    setPositionSpinValues(0.0, 0.0, 0.0);
    setRotationSpinValues(0.0, 0.0, 0.0);
    clearSpecializedFields();
}

RobotOsgModelInfo RobotSceneModelPropertyPage::currentModelInfo() const
{
    RobotOsgModelInfo info = modelInfo_;
    info.positionX = positionXSpin_->value();
    info.positionY = positionYSpin_->value();
    info.positionZ = positionZSpin_->value();
    info.rotationX = rotationXSpin_->value();
    info.rotationY = rotationYSpin_->value();
    info.rotationZ = rotationZSpin_->value();
    return info;
}

void RobotSceneModelPropertyPage::onPositionSpinChanged(double)
{
    if (loadingTransformUi_ || !isVisible())
    {
        return;
    }
    emitPreview(RobotOsgModelPreviewData::Kind::Position);
    emitCommitted();
}

void RobotSceneModelPropertyPage::onRotationSpinChanged(double)
{
    if (loadingTransformUi_ || !isVisible())
    {
        return;
    }
    emitPreview(RobotOsgModelPreviewData::Kind::Rotation);
    emitCommitted();
}

void RobotSceneModelPropertyPage::emitPreview(RobotOsgModelPreviewData::Kind kind)
{
    RobotOsgModelPreviewData preview;
    preview.kind = kind;
    if (kind == RobotOsgModelPreviewData::Kind::Position)
    {
        preview.x = positionXSpin_->value();
        preview.y = positionYSpin_->value();
        preview.z = positionZSpin_->value();
    }
    else
    {
        preview.x = rotationXSpin_->value();
        preview.y = rotationYSpin_->value();
        preview.z = rotationZSpin_->value();
    }
    emit previewChanged(RobotPropertyPayload::make(pageId(), preview));
}

void RobotSceneModelPropertyPage::emitCommitted()
{
    emit committed(RobotPropertyPayload::make(pageId(), currentModelInfo()));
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

ROBOT_REGISTER_PROPERTY_PAGE("cadModel", RobotCadModelPropertyPage)
ROBOT_REGISTER_PROPERTY_PAGE("poseWaypoint", RobotPoseWaypointPropertyPage)

RobotCadModelPropertyPage::RobotCadModelPropertyPage(QWidget* parent)
    : RobotSceneModelPropertyPage(RobotPropertyPageIds::CadModel, tr("模型属性"), parent)
{
    finalizeSpecializedUi();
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
    : RobotSceneModelPropertyPage(RobotPropertyPageIds::PoseWaypoint, tr("点位属性"), parent)
{
    finalizeSpecializedUi();
}
