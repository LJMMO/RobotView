#ifndef _ROBOTVIEW_PROPERTY_PAGE_REGISTRY_H_
#define _ROBOTVIEW_PROPERTY_PAGE_REGISTRY_H_
#include "RobotExport.h"

#include <QHash>
#include <QString>
#include <QStringList>

#include <functional>

class QWidget;
class RobotPropertyPage;

class ROBOTMODELVIEWER_API RobotPropertyPageRegistry
{
public:
    using PageFactory = std::function<RobotPropertyPage*(QWidget* parent)>;

    static RobotPropertyPageRegistry& instance();

    bool registerPage(const QString& pageId, PageFactory factory);
    RobotPropertyPage* create(const QString& pageId, QWidget* parent) const;

    QStringList pageIds() const { return factories_.keys(); }
    bool contains(const QString& pageId) const { return factories_.contains(pageId); }

    RobotPropertyPageRegistry() = default;

private:
    QHash<QString, PageFactory> factories_;
};

#endif
