#ifndef _ROBOTMODELVIEWER_TRAJECTORY_PLANNING_PANEL_H_
#define _ROBOTMODELVIEWER_TRAJECTORY_PLANNING_PANEL_H_
#include "RobotExport.h"

#include "planning/RobotPointCloudNormalEstimator.h"

#include <QWidget>

class QCheckBox;
class QDoubleSpinBox;
class QLabel;
class QSpinBox;
class QTreeWidget;
class RobotDataManager;

/// 左侧「轨迹规划」停靠面板：选择点云/特征块并直接对点云估计法向（不涉及机器人）。
class ROBOTMODELVIEWER_API RobotTrajectoryPlanningPanel : public QWidget
{
    Q_OBJECT

public:
    explicit RobotTrajectoryPlanningPanel(QWidget* parent = nullptr);

    void setDataManager(RobotDataManager* manager);
    void refreshPointCloudList();

signals:
    void computeNormalsRequested(
        const QString& cloudModelId,
        int blockIndex,
        const RobotPointCloudNormalEstimateParams& params);

private slots:
    void onRefreshClicked();
    void onComputeNormalsClicked();

private:
    struct Selection
    {
        QString modelId;
        int blockIndex = -1;
        bool valid = false;
    };

    Selection currentSelection() const;
    RobotPointCloudNormalEstimateParams currentParams() const;
    void setStatus(const QString& text);

    RobotDataManager* dataManager_ = nullptr;
    QTreeWidget* cloudTree_ = nullptr;
    QSpinBox* kSearchSpin_ = nullptr;
    QDoubleSpinBox* radiusSpin_ = nullptr;
    QCheckBox* useRadiusCheck_ = nullptr;
    QCheckBox* flipNormalCheck_ = nullptr;
    QCheckBox* orientViewpointCheck_ = nullptr;
    QLabel* statusLabel_ = nullptr;
};

#endif // _ROBOTMODELVIEWER_TRAJECTORY_PLANNING_PANEL_H_
