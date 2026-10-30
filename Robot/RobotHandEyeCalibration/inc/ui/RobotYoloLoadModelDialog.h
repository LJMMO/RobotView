#ifndef _ROBOTHANDEYE_YOLO_LOAD_MODEL_DIALOG_H_
#define _ROBOTHANDEYE_YOLO_LOAD_MODEL_DIALOG_H_
#include "RobotExport.h"

#include <QDialog>
#include <QString>

class QLineEdit;
class QPushButton;
class QSpinBox;

class ROBOTHANDEYECALIBRATION_API RobotYoloLoadModelDialog : public QDialog
{
    Q_OBJECT

public:
    explicit RobotYoloLoadModelDialog(QWidget* parent = nullptr);

    QString modelPath() const;
    int inputWidth() const;
    int inputHeight() const;

    void setModelPath(const QString& path);
    void setDefaultBrowseDirectory(const QString& directory);
    void setResolution(int width, int height);
    void setResolutionError(const QString& message);

signals:
    void modelPathChanged(const QString& path);

private slots:
    void onBrowseModel();

private:
    void setupUi();
    void snapResolutionSpin(QSpinBox* spin);

    QLineEdit* modelPathEdit_ = nullptr;
    QPushButton* browseButton_ = nullptr;
    QSpinBox* modelWidthSpin_ = nullptr;
    QSpinBox* modelHeightSpin_ = nullptr;
    QString defaultBrowseDirectory_;
};

#endif // _ROBOTHANDEYE_YOLO_LOAD_MODEL_DIALOG_H_
