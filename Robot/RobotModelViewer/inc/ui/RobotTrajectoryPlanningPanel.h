#ifndef _ROBOTMODELVIEWER_TRAJECTORY_PLANNING_PANEL_H_
#define _ROBOTMODELVIEWER_TRAJECTORY_PLANNING_PANEL_H_
#include "RobotExport.h"

#include "planning/RobotFeatureRelativeHeightEstimator.h"
#include "planning/RobotPointCloudNormalEstimator.h"

#include <QWidget>

class QCheckBox;
class QDoubleSpinBox;
class QLabel;
class QSpinBox;
class QTreeWidget;
class RobotDataManager;

/// 左侧「轨迹规划」停靠面板：法向估计、特征相对高度、导出特征点云。
class ROBOTMODELVIEWER_API RobotTrajectoryPlanningPanel : public QWidget
{
    Q_OBJECT

public:
    explicit RobotTrajectoryPlanningPanel(QWidget* parent = nullptr);

    void setDataManager(RobotDataManager* manager);
    void refreshPointCloudList();
    void setFeatureHeightResultText(const QString& text);

signals:
    void computeNormalsRequested(
        const QString& cloudModelId,
        int blockIndex,
        const RobotPointCloudNormalEstimateParams& params);
    void computeFeatureHeightRequested(
        const QString& cloudModelId,
        int blockIndex,
        const RobotFeatureRelativeHeightParams& params);
    void exportFeatureCloudRequested(const QString& cloudModelId, int blockIndex);
    /// blockIndex < 0 表示清除视线；enabled 为是否显示。
    void featureSightLinesRequested(
        const QString& cloudModelId,
        int blockIndex,
        bool enabled);

private slots:
    void onRefreshClicked();
    void onComputeNormalsClicked();
    void onComputeFeatureHeightClicked();
    void onExportFeatureCloudClicked();
    void onCloudTreeSelectionChanged();
    void onShowSightLinesToggled(bool checked);

private:
    struct Selection
    {
        QString modelId;
        int blockIndex = -1;
        bool valid = false;
    };

    Selection currentSelection() const;
    void emitFeatureSightLinesForCurrentSelection();
    RobotPointCloudNormalEstimateParams currentNormalParams() const;
    RobotFeatureRelativeHeightParams currentHeightParams() const;
    void setStatus(const QString& text);

    RobotDataManager* dataManager_ = nullptr;
    QTreeWidget* cloudTree_ = nullptr;
    QSpinBox* kSearchSpin_ = nullptr;
    QDoubleSpinBox* radiusSpin_ = nullptr;
    QCheckBox* useRadiusCheck_ = nullptr;
    QCheckBox* flipNormalCheck_ = nullptr;
    QCheckBox* orientViewpointCheck_ = nullptr;
    QCheckBox* showSightLinesCheck_ = nullptr;
    QDoubleSpinBox* heightNeighborhoodRadiusSpin_ = nullptr;
    QLabel* heightResultLabel_ = nullptr;
    QLabel* statusLabel_ = nullptr;
};

#endif // _ROBOTMODELVIEWER_TRAJECTORY_PLANNING_PANEL_H_
