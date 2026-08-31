#include "ui/RobotPropertyPagesInit.h"

#include "ui/RobotPropertyMetaTypes.h"
#include "ui/properties/RobotPropertyPageRegistry.h"
#include "ui/RobotPropertyPageIds.h"
#include "ui/properties/RobotEmptyPropertyPage.h"

void robotInitPropertyPanel()
{
    robotRegisterPropertyMetaTypes();

    if (!RobotPropertyPageRegistry::instance().contains(RobotPropertyPageIds::Empty))
    {
        RobotPropertyPageRegistry::instance().registerPage(
            RobotPropertyPageIds::Empty,
            [](QWidget* parent) { return new RobotEmptyPropertyPage(parent); });
    }
}
