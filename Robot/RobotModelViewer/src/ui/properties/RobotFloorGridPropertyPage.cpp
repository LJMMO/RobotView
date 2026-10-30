#include "ui/properties/RobotFloorGridPropertyPage.h"

#include "ui/RobotPropertyPageIds.h"
#include "ui/properties/RobotPropertyPageRegistration.h"
#include "ui/properties/RobotPropertyPayloadTypes.h"
#include "ui/properties/RobotPropertyFormUtils.h"

#include <QCheckBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QLabel>
#include <QSpinBox>
#include <QVBoxLayout>

using namespace RobotPropertyFormUtils;

namespace
{
QDoubleSpinBox* createFloorSpin(QWidget* parent, double step)
{
    auto* spin = new QDoubleSpinBox(parent);
    spin->setRange(-1000000.0, 1000000.0);
    spin->setDecimals(1);
    spin->setSingleStep(step);
    spin->setKeyboardTracking(false);
    return spin;
}
} // namespace

ROBOT_REGISTER_PROPERTY_PAGE("floorGrid", RobotFloorGridPropertyPage)

RobotFloorGridPropertyPage::RobotFloorGridPropertyPage(QWidget* parent)
    : RobotPropertyPage(RobotPropertyPageIds::FloorGrid, tr("世界地板网格"), parent)
{
    setupUi();
}

bool RobotFloorGridPropertyPage::load(const RobotPropertyPayload& payload)
{
    RobotWorldFloorGridParams params;
    if (!payload.tryGet(params))
    {
        return false;
    }
    setFloorSpinValues(params);
    return true;
}

void RobotFloorGridPropertyPage::setupUi()
{
    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(0, 0, 0, 0);

    auto* formHost = new QWidget(this);
    auto* form = new QFormLayout(formHost);
    form->setContentsMargins(0, 0, 0, 0);
    form->setSpacing(10);

    floorCellSizeSpin_ = createFloorSpin(formHost, 10.0);
    floorCellSizeSpin_->setMinimum(1.0);
    floorCountXSpin_ = new QSpinBox(formHost);
    floorCountXSpin_->setRange(1, 2000);
    floorCountYSpin_ = new QSpinBox(formHost);
    floorCountYSpin_->setRange(1, 2000);
    floorMinXSpin_ = createFloorSpin(formHost, 50.0);
    floorMinYSpin_ = createFloorSpin(formHost, 50.0);
    floorMaxXSpin_ = createFloorSpin(formHost, 50.0);
    floorMaxYSpin_ = createFloorSpin(formHost, 50.0);
    floorVisibleCheck_ = new QCheckBox(tr("显示地板网格"), formHost);

    form->addRow(createFieldLabel(tr("网格大小(mm)"), formHost), floorCellSizeSpin_);
    form->addRow(createFieldLabel(tr("X 方向格数"), formHost), floorCountXSpin_);
    form->addRow(createFieldLabel(tr("Y 方向格数"), formHost), floorCountYSpin_);
    form->addRow(createFieldLabel(tr("边界 MinX"), formHost), floorMinXSpin_);
    form->addRow(createFieldLabel(tr("边界 MinY"), formHost), floorMinYSpin_);
    form->addRow(createFieldLabel(tr("边界 MaxX"), formHost), floorMaxXSpin_);
    form->addRow(createFieldLabel(tr("边界 MaxY"), formHost), floorMaxYSpin_);
    form->addRow(QString(), floorVisibleCheck_);

    const auto spinChanged = QOverload<double>::of(&QDoubleSpinBox::valueChanged);
    connect(floorCellSizeSpin_, spinChanged, this, &RobotFloorGridPropertyPage::onFloorParamChanged);
    connect(floorMinXSpin_, spinChanged, this, &RobotFloorGridPropertyPage::onFloorParamChanged);
    connect(floorMinYSpin_, spinChanged, this, &RobotFloorGridPropertyPage::onFloorParamChanged);
    connect(floorMaxXSpin_, spinChanged, this, &RobotFloorGridPropertyPage::onFloorParamChanged);
    connect(floorMaxYSpin_, spinChanged, this, &RobotFloorGridPropertyPage::onFloorParamChanged);
    connect(
        floorCountXSpin_,
        QOverload<int>::of(&QSpinBox::valueChanged),
        this,
        &RobotFloorGridPropertyPage::onFloorParamChanged);
    connect(
        floorCountYSpin_,
        QOverload<int>::of(&QSpinBox::valueChanged),
        this,
        &RobotFloorGridPropertyPage::onFloorParamChanged);
    connect(floorVisibleCheck_, &QCheckBox::toggled, this, &RobotFloorGridPropertyPage::onFloorParamChanged);

    root->addWidget(formHost);
    root->addStretch();
}

void RobotFloorGridPropertyPage::clear()
{
    setFloorSpinValues(RobotWorldFloorGridParams{});
}

void RobotFloorGridPropertyPage::onFloorParamChanged()
{
    if (loadingFloorUi_ || !isVisible())
    {
        return;
    }

    RobotWorldFloorGridParams params = currentFloorParams();
    const QObject* senderObj = sender();
    const bool countEdited = (senderObj == floorCountXSpin_ || senderObj == floorCountYSpin_);
    const bool cellEdited = (senderObj == floorCellSizeSpin_);
    if (countEdited || cellEdited)
    {
        params.setCellCountX(floorCountXSpin_->value());
        params.setCellCountY(floorCountYSpin_->value());
    }
    params.normalize();
    setFloorSpinValues(params);
    emit committed(RobotPropertyPayload::make(RobotPropertyPageIds::FloorGrid, params));
}

RobotWorldFloorGridParams RobotFloorGridPropertyPage::currentFloorParams() const
{
    RobotWorldFloorGridParams params;
    params.cellSizeMm = floorCellSizeSpin_->value();
    params.boundMinX = floorMinXSpin_->value();
    params.boundMinY = floorMinYSpin_->value();
    params.boundMaxX = floorMaxXSpin_->value();
    params.boundMaxY = floorMaxYSpin_->value();
    params.visible = floorVisibleCheck_->isChecked();
    params.normalize();
    return params;
}

void RobotFloorGridPropertyPage::setFloorSpinValues(const RobotWorldFloorGridParams& params)
{
    loadingFloorUi_ = true;
    floorCellSizeSpin_->setValue(params.cellSizeMm);
    floorCountXSpin_->setValue(params.cellCountX());
    floorCountYSpin_->setValue(params.cellCountY());
    floorMinXSpin_->setValue(params.boundMinX);
    floorMinYSpin_->setValue(params.boundMinY);
    floorMaxXSpin_->setValue(params.boundMaxX);
    floorMaxYSpin_->setValue(params.boundMaxY);
    floorVisibleCheck_->setChecked(params.visible);
    loadingFloorUi_ = false;
}
