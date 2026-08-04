#ifndef _ROBOTVIEW_CALIBRATION_SAMPLE_LIST_DIALOG_H_
#define _ROBOTVIEW_CALIBRATION_SAMPLE_LIST_DIALOG_H_
#include "RobotExport.h"

#include "calibration/RobotCalibrationSession.h"

#include <QDialog>

class QTableWidget;

class ROBOTHANDEYECALIBRATION_API RobotCalibrationSampleListDialog : public QDialog
{
    Q_OBJECT

public:
    explicit RobotCalibrationSampleListDialog(RobotCalibrationSession* session, QWidget* parent = nullptr);

    bool samplesChanged() const;

private slots:
    void refreshTable();
    void onRemoveSelected();
    void onClearAll();

private:
    RobotCalibrationSession* session_ = nullptr;
    QTableWidget* sampleTable_ = nullptr;
    bool samplesChanged_ = false;
};

#endif // _ROBOTVIEW_CALIBRATION_SAMPLE_LIST_DIALOG_H_
