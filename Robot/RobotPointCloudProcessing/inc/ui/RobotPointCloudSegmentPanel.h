#ifndef _ROBOTPOINTCLOUDPROCESSING_SEGMENT_PANEL_H_
#define _ROBOTPOINTCLOUDPROCESSING_SEGMENT_PANEL_H_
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

class ROBOTPOINTCLOUDPROCESSING_API RobotPointCloudSegmentPanel : public QWidget
{
    Q_OBJECT

public:
    explicit RobotPointCloudSegmentPanel(QWidget* parent = nullptr);

    void setDataManager(RobotDataManager* manager);
    void refreshCloudList();

signals:
    void processedCloudReady(const std::shared_ptr<RobotPointCloudModel>& model);
    void statusMessage(const QString& message);

private slots:
    void onSegmentClicked();
    void onKindChanged(int index);

private:
    void setBusy(bool busy);
    QString selectedCloudId() const;

    RobotDataManager* dataManager_ = nullptr;
    RobotPointCloudComboBox* cloudCombo_ = nullptr;
    QComboBox* kindCombo_ = nullptr;
    QStackedWidget* paramStack_ = nullptr;
    QDoubleSpinBox* planeDistSpin_ = nullptr;
    QSpinBox* planeIterSpin_ = nullptr;
    QCheckBox* keepInliersCheck_ = nullptr;
    QDoubleSpinBox* clusterTolSpin_ = nullptr;
    QSpinBox* clusterMinSpin_ = nullptr;
    QSpinBox* clusterMaxSpin_ = nullptr;
    QSpinBox* maxClustersSpin_ = nullptr;
    QPushButton* runButton_ = nullptr;
    QLabel* statusLabel_ = nullptr;
    bool busy_ = false;
};

#endif // _ROBOTPOINTCLOUDPROCESSING_SEGMENT_PANEL_H_
