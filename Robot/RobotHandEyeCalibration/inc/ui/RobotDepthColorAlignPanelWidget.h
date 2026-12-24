#ifndef _ROBOTHANDEYE_DEPTH_COLOR_ALIGN_PANEL_WIDGET_H_
#define _ROBOTHANDEYE_DEPTH_COLOR_ALIGN_PANEL_WIDGET_H_
#include "RobotExport.h"

#include "calibration/RobotDepthColorAlignSession.h"
#include "core/RobotTypes.h"
#include "vision/RobotCameraModel.h"

#include <QWidget>

class QLabel;
class QListWidget;
class QPushButton;

class ROBOTHANDEYECALIBRATION_API RobotDepthColorAlignPanelWidget : public QWidget
{
    Q_OBJECT

public:
    explicit RobotDepthColorAlignPanelWidget(QWidget* parent = nullptr);

    RobotCameraIntrinsics colorIntrinsics() const;
    RobotCameraIntrinsics depthIntrinsics() const;
    bool depthSameAsColor() const;
    BoardParams boardParams() const;
    double depthMmScale() const;

    void setColorIntrinsics(const RobotCameraIntrinsics& intrinsics);
    void setDepthIntrinsics(const RobotCameraIntrinsics& intrinsics, bool sameAsColor);
    void setBoardParams(const BoardParams& board);
    void setDepthMmScale(double scale);
    void setPoseRows(const QStringList& rows, int currentIndex);
    void setResultText(const QString& text);
    void setStatusText(const QString& text);
    void setAlignResultVisible(bool visible);

signals:
    void loadFolderRequested();
    void addPairRequested();
    void recircleRequested();
    void solveAndAlignRequested();
    void showAlignResultRequested();
    void exportAlignedRequested();
    void poseSelected(int index);
    void parametersChanged();

private:
    void setupUi();
    void refreshParameterSummary();
    void editParameters();

    RobotCameraIntrinsics colorIntrinsics_;
    RobotCameraIntrinsics depthIntrinsics_;
    bool depthSameAsColor_ = true;
    BoardParams board_;
    double depthMmScale_ = 1.0;

    QLabel* parameterSummaryLabel_ = nullptr;
    QListWidget* poseList_ = nullptr;
    QPushButton* showResultButton_ = nullptr;
    QLabel* resultLabel_ = nullptr;
    QLabel* statusLabel_ = nullptr;
};

#endif // _ROBOTHANDEYE_DEPTH_COLOR_ALIGN_PANEL_WIDGET_H_
