#ifndef _ROBOTPOINTCLOUDPROCESSING_MATCH_PANEL_H_
#define _ROBOTPOINTCLOUDPROCESSING_MATCH_PANEL_H_
#include "RobotExport.h"

#include "registration/RobotPointCloudIcpMatcher.h"

#include <QWidget>

#include <memory>

class RobotPointCloudComboBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QPushButton;
class QSpinBox;
class ROBOTBACKEND_API RobotDataManager;
class ROBOTPCL_API RobotPointCloudModel;

class ROBOTPOINTCLOUDPROCESSING_API RobotPointCloudMatchPanel : public QWidget
{
    Q_OBJECT

public:
    explicit RobotPointCloudMatchPanel(QWidget* parent = nullptr);

    void setDataManager(RobotDataManager* manager);
    void refreshCloudList();

signals:
    void processedCloudReady(const std::shared_ptr<RobotPointCloudModel>& model);
    void statusMessage(const QString& message);

private slots:
    void onMatchClicked();

private:
    void setBusy(bool busy);
    QString selectedCloudId(const QComboBox* combo) const;

    RobotDataManager* dataManager_ = nullptr;
    RobotPointCloudComboBox* sourceCombo_ = nullptr;
    RobotPointCloudComboBox* targetCombo_ = nullptr;
    QDoubleSpinBox* maxCorrSpin_ = nullptr;
    QSpinBox* maxIterSpin_ = nullptr;
    QDoubleSpinBox* voxelSpin_ = nullptr;
    QPushButton* matchButton_ = nullptr;
    QLabel* resultLabel_ = nullptr;
    QLabel* statusLabel_ = nullptr;
    bool busy_ = false;
};

#endif // _ROBOTPOINTCLOUDPROCESSING_MATCH_PANEL_H_
