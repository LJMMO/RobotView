#include "ui/properties/RobotEmptyPropertyPage.h"

#include "ui/RobotPropertyPageIds.h"
#include "ui/properties/RobotPropertyPageRegistration.h"

#include <QLabel>
#include <QVBoxLayout>

ROBOT_REGISTER_PROPERTY_PAGE("empty", RobotEmptyPropertyPage)

RobotEmptyPropertyPage::RobotEmptyPropertyPage(QWidget* parent)
    : RobotPropertyPage(RobotPropertyPageIds::Empty, tr("属性"), parent)
{
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(0, 24, 0, 0);
    auto* label = new QLabel(tr("在三维视图中点击模型，或在数据管理器中选择对象。"), this);
    label->setWordWrap(true);
    label->setStyleSheet(QStringLiteral("color: #80868b; line-height: 1.5;"));
    layout->addWidget(label);
    layout->addStretch();
}

bool RobotEmptyPropertyPage::load(const RobotPropertyPayload& payload)
{
    return payload.pageId() == RobotPropertyPageIds::Empty;
}

void RobotEmptyPropertyPage::clear()
{
}
