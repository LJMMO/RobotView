#ifndef _ROBOTVIEW_EMPTY_PROPERTY_PAGE_H_
#define _ROBOTVIEW_EMPTY_PROPERTY_PAGE_H_
#include "RobotExport.h"

#include "ui/properties/RobotPropertyPage.h"

class ROBOTMODELVIEWER_API RobotEmptyPropertyPage : public RobotPropertyPage
{
    Q_OBJECT

public:
    explicit RobotEmptyPropertyPage(QWidget* parent = nullptr);

    bool load(const RobotPropertyPayload& payload) override;
    void clear() override;
};

#endif
