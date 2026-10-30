#ifndef _ROBOTVIEW_PROPERTY_PAGE_REGISTRATION_H_
#define _ROBOTVIEW_PROPERTY_PAGE_REGISTRATION_H_

#include "ui/properties/RobotPropertyPageRegistry.h"

#include <QWidget>

#define ROBOT_REGISTER_PROPERTY_PAGE(PageId, ClassName)                     \
    namespace                                                               \
    {                                                                       \
    const bool s_##ClassName##_registered =                                 \
        RobotPropertyPageRegistry::instance().registerPage(                 \
            QStringLiteral(PageId),                                         \
            [](QWidget* parent) { return new ClassName(parent); });         \
    }

#endif
