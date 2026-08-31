#ifndef _ROBOTVIEW_FLOOR_GRID_PROPERTY_PAGE_H_
#define _ROBOTVIEW_FLOOR_GRID_PROPERTY_PAGE_H_
#include "RobotExport.h"

#include "model/RobotWorldFloorGrid.h"
#include "ui/properties/RobotPropertyPage.h"

class QCheckBox;
class QDoubleSpinBox;
class QSpinBox;

class ROBOTMODELVIEWER_API RobotFloorGridPropertyPage : public RobotPropertyPage
{
    Q_OBJECT

public:
    explicit RobotFloorGridPropertyPage(QWidget* parent = nullptr);

    bool load(const RobotPropertyPayload& payload) override;
    void clear() override;

private slots:
    void onFloorParamChanged();

private:
    void setupUi();
    void setFloorSpinValues(const RobotWorldFloorGridParams& params);
    RobotWorldFloorGridParams currentFloorParams() const;

    QDoubleSpinBox* floorCellSizeSpin_ = nullptr;
    QSpinBox* floorCountXSpin_ = nullptr;
    QSpinBox* floorCountYSpin_ = nullptr;
    QDoubleSpinBox* floorMinXSpin_ = nullptr;
    QDoubleSpinBox* floorMinYSpin_ = nullptr;
    QDoubleSpinBox* floorMaxXSpin_ = nullptr;
    QDoubleSpinBox* floorMaxYSpin_ = nullptr;
    QCheckBox* floorVisibleCheck_ = nullptr;
    bool loadingFloorUi_ = false;
};

#endif
