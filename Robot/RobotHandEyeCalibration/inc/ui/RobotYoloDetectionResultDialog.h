#ifndef _ROBOTHANDEYE_YOLO_DETECTION_RESULT_DIALOG_H_
#define _ROBOTHANDEYE_YOLO_DETECTION_RESULT_DIALOG_H_
#include "RobotExport.h"

#include "vision/RobotYoloSegTypes.h"

#include <QDialog>
#include <QList>

#include <vector>

class QTableWidget;

class ROBOTHANDEYECALIBRATION_API RobotYoloDetectionResultDialog : public QDialog
{
    Q_OBJECT

public:
    explicit RobotYoloDetectionResultDialog(QWidget* parent = nullptr);

    void setDetections(const std::vector<RobotYoloSegDetection>& detections);
    void setDetectionStates(
        const std::vector<RobotYoloSegDetection>& detections,
        const std::vector<bool>& removedFlags);
    std::vector<RobotYoloSegDetection> activeDetections() const;
    std::vector<RobotYoloSegDetection> allDetections() const;
    std::vector<bool> removedFlags() const;
    bool resultChanged() const { return resultChanged_; }

signals:
    void detectionsChanged();

private slots:
    void refreshTable();
    void onRemoveSelected();
    void onRestoreSelected();
    void onRemoveAll();
    void onRestoreAll();
    void showContextMenu(const QPoint& position);

private:
    struct DetectionItem
    {
        RobotYoloSegDetection detection;
        bool removed = false;
    };

    int detectionArea(const RobotYoloSegDetection& detection) const;
    void setRowsRemoved(const QList<int>& rows, bool removed);
    void applyChange();
    QList<int> collectSelectedRows() const;

    std::vector<DetectionItem> items_;
    QTableWidget* resultTable_ = nullptr;
    bool resultChanged_ = false;
};

#endif // _ROBOTHANDEYE_YOLO_DETECTION_RESULT_DIALOG_H_
