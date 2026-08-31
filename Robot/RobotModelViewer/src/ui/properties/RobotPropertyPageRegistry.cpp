#include "ui/properties/RobotPropertyPageRegistry.h"

#include "ui/properties/RobotPropertyPage.h"

#include <QDebug>
#include <QGlobalStatic>

Q_GLOBAL_STATIC(RobotPropertyPageRegistry, s_registry)

RobotPropertyPageRegistry& RobotPropertyPageRegistry::instance()
{
    return *s_registry;
}

bool RobotPropertyPageRegistry::registerPage(const QString& pageId, PageFactory factory)
{
    if (pageId.isEmpty() || !factory)
    {
        qWarning() << "[PropertyPanel] invalid page registration:" << pageId;
        return false;
    }
    if (factories_.contains(pageId))
    {
        qWarning() << "[PropertyPanel] duplicate page id rejected:" << pageId;
        return false;
    }
    factories_.insert(pageId, std::move(factory));
    return true;
}

RobotPropertyPage* RobotPropertyPageRegistry::create(const QString& pageId, QWidget* parent) const
{
    const auto it = factories_.constFind(pageId);
    if (it == factories_.constEnd())
    {
        return nullptr;
    }
    return it.value()(parent);
}
