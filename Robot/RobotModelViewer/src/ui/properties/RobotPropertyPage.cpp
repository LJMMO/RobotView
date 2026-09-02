#include "ui/properties/RobotPropertyPage.h"

RobotPropertyPage::RobotPropertyPage(QWidget* parent)
    : QWidget(parent)
{
}

RobotPropertyPage::RobotPropertyPage(const QString& pageId, const QString& defaultTitle, QWidget* parent)
    : QWidget(parent)
    , pageId_(pageId)
    , title_(defaultTitle)
{
}

QString RobotPropertyPage::title() const
{
    return title_.isEmpty() ? tr("属性") : title_;
}

bool RobotPropertyPage::load(const RobotPropertyPayload& payload)
{
    Q_UNUSED(payload);
    return false;
}

void RobotPropertyPage::clear()
{
    baselinePayload_ = RobotPropertyPayload();
}

void RobotPropertyPage::setBaselinePayload(const RobotPropertyPayload& payload)
{
    baselinePayload_ = payload;
}
