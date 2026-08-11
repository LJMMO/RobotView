#ifndef _ROBOTPOINTCLOUDPROCESSING_FILTER_PANEL_H_
#define _ROBOTPOINTCLOUDPROCESSING_FILTER_PANEL_H_
#include "RobotExport.h"

#include <QWidget>

#include <memory>

class RobotPointCloudComboBox;
class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QPushButton;
class QSpinBox;
class QStackedWidget;
class ROBOTBACKEND_API RobotDataManager;
class ROBOTPCL_API RobotPointCloudModel;

class ROBOTPOINTCLOUDPROCESSING_API RobotPointCloudFilterPanel : public QWidget
{
    Q_OBJECT

public:
    explicit RobotPointCloudFilterPanel(QWidget* parent = nullptr);

    void setDataManager(RobotDataManager* manager);
    void refreshCloudList();

signals:
    void processedCloudReady(const std::shared_ptr<RobotPointCloudModel>& model);
    void statusMessage(const QString& message);

private slots:
    void onFilterClicked();
    void onKindChanged(int index);

private:
    void setBusy(bool busy);
    QString selectedCloudId() const;

    RobotDataManager* dataManager_ = nullptr;
    RobotPointCloudComboBox* cloudCombo_ = nullptr;
    QComboBox* kindCombo_ = nullptr;
    QStackedWidget* paramStack_ = nullptr;
    QDoubleSpinBox* voxelSpin_ = nullptr;
    QSpinBox* meanKSpin_ = nullptr;
    QDoubleSpinBox* stddevSpin_ = nullptr;
    QDoubleSpinBox* passMinSpin_ = nullptr;
    QDoubleSpinBox* passMaxSpin_ = nullptr;
    QCheckBox* passNegativeCheck_ = nullptr;
    QPushButton* runButton_ = nullptr;
    QLabel* statusLabel_ = nullptr;
    bool busy_ = false;
};

#endif // _ROBOTPOINTCLOUDPROCESSING_FILTER_PANEL_H_
