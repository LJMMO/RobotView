#include "ui/properties/RobotSignalBindingPropertyPage.h"

#include "ui/RobotPropertyPageIds.h"
#include "ui/properties/RobotPropertyPageRegistration.h"
#include "ui/properties/RobotPropertyFormUtils.h"
#include "ui/properties/RobotPropertyPayloadTypes.h"
#include <algorithm>
#include <QCheckBox>
#include <QComboBox>
#include <QFormLayout>
#include <QLabel>
#include <QVBoxLayout>

using namespace RobotPropertyFormUtils;

ROBOT_REGISTER_PROPERTY_PAGE("signalBinding", RobotSignalBindingPropertyPage)

RobotSignalBindingPropertyPage::RobotSignalBindingPropertyPage(QWidget* parent)
    : RobotPropertyPage(RobotPropertyPageIds::SignalBinding, tr("信号绑定"), parent)
{
    setupUi();
}
void RobotSignalBindingPropertyPage::setupUi()
{
    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(0, 0, 0, 0);
    auto* formHost = new QWidget(this);
    auto* form = new QFormLayout(formHost);

    sourceCombo_ = new QComboBox(formHost);
    targetCombo_ = new QComboBox(formHost);
    invertCheck_ = new QCheckBox(tr("取反"), formHost);

    form->addRow(createFieldLabel(tr("输出"), formHost), sourceCombo_);
    form->addRow(createFieldLabel(tr("输入"), formHost), targetCombo_);
    form->addRow(QString(), invertCheck_);
    root->addWidget(formHost);
    root->addStretch();

    connect(sourceCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &RobotSignalBindingPropertyPage::onFieldEdited);
    connect(targetCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &RobotSignalBindingPropertyPage::onFieldEdited);
    connect(invertCheck_, &QCheckBox::toggled, this, &RobotSignalBindingPropertyPage::onFieldEdited);
}

bool RobotSignalBindingPropertyPage::load(const RobotPropertyPayload& payload)
{
    RobotSignalBindingData data;
    if (!payload.tryGet(data))
    {
        return false;
    }

    loading_ = true;
    binding_ = data.binding;
    objectIds_ = data.virtualIds;
    QStringList objectNames = data.virtualNames;
    for (int index = 0; index < data.endpointIds.size(); ++index)
    {
        if (!objectIds_.contains(data.endpointIds.at(index)))
        {
            objectIds_.append(data.endpointIds.at(index));
            objectNames.append(index < data.endpointNames.size() ? data.endpointNames.at(index) : data.endpointIds.at(index));
        }
    }

    sourceCombo_->clear();
    targetCombo_->clear();
    sourceCombo_->addItems(objectNames);
    targetCombo_->addItems(objectNames);
    sourceCombo_->setCurrentIndex(std::max(0, objectIds_.indexOf(binding_.sourceId)));
    targetCombo_->setCurrentIndex(std::max(0, objectIds_.indexOf(binding_.targetId)));
    invertCheck_->setChecked(binding_.invert);
    loading_ = false;
    return true;
}
void RobotSignalBindingPropertyPage::clear()
{
    loading_ = true;
    binding_ = {};
    objectIds_.clear();
    sourceCombo_->clear();
    targetCombo_->clear();
    invertCheck_->setChecked(false);
    loading_ = false;
}

void RobotSignalBindingPropertyPage::onFieldEdited()
{
    if (loading_)
    {
        return;
    }

    const int sourceIndex = sourceCombo_->currentIndex();
    const int targetIndex = targetCombo_->currentIndex();
    if (sourceIndex >= 0 && sourceIndex < objectIds_.size())
    {
        binding_.sourceId = objectIds_.at(sourceIndex);
    }
    if (targetIndex >= 0 && targetIndex < objectIds_.size())
    {
        binding_.targetId = objectIds_.at(targetIndex);
    }
    binding_.invert = invertCheck_->isChecked();
    emit committed(RobotPropertyPayload::make(RobotPropertyPageIds::SignalBinding, binding_));
}
