#ifndef _ROBOTHANDEYE_YOLO_SEG_PANEL_WIDGET_H_
#define _ROBOTHANDEYE_YOLO_SEG_PANEL_WIDGET_H_
#include "RobotExport.h"

#include "vision/RobotCameraModel.h"
#include "vision/RobotDepthImageInfo.h"
#include "vision/RobotYoloSegTypes.h"

#include <QWidget>

class QDoubleSpinBox;
class QLineEdit;
class QLabel;
class QPushButton;

class ROBOTHANDEYECALIBRATION_API RobotYoloSegPanelWidget : public QWidget
{
    Q_OBJECT

public:
    explicit RobotYoloSegPanelWidget(QWidget* parent = nullptr);

    QString selectedImagePath() const { return selectedImagePath_; }
    QString selectedDepthPath() const { return selectedDepthPath_; }
    QString loadedModelPath() const { return loadedModelPath_; }
    double depthScale() const;
    RobotYoloSegParams currentParams() const;
    RobotCameraIntrinsics currentCameraIntrinsics() const;
    int modelInputWidth() const { return modelInputWidth_; }
    int modelInputHeight() const { return modelInputHeight_; }
    bool isModelLoaded() const { return modelLoaded_; }

    void setBusy(bool busy);
    void setStatusText(const QString& text);
    void setInferenceResult(const RobotYoloSegResult& result, const QString& imagePath);
    void updateDetectionSummary(int activeCount, int totalCount);
    void clearDetectionResults();
    void setImageResolutionInfo(int width, int height, const QString& formatNote = QString());
    void setModelLoaded(bool loaded);
    void setModelInfo(const QString& modelPath, int width, int height);
    void syncModelPreparedState(bool prepared);
    void applyUiSettings(const RobotCameraIntrinsics& intrinsics, double depthScale);
    /// 若默认测试 RGB/深度图存在则自动选中（对话框起始目录也指向该目录）。
    void applyDefaultSampleImagesIfAvailable();

signals:
    void imageSelected(const QString& imagePath);
    void loadModelRequested();
    void inferRequested();
    void viewDetectionResultsRequested();
    void projectionSettingsChanged();

private slots:
    void onSelectImage();
    void onSelectDepth();
    void onLoadModel();
    void onInfer();
    void onViewDetectionResults();
    void onProjectionSettingsEdited();

private:
    void setupUi();
    bool applySelectedImage(const QString& filePath);
    bool applySelectedDepth(const QString& filePath);
    QString imageBrowseStartPath() const;
    QString depthBrowseStartPath() const;
    void updateDetectionButton();
    void refreshActionButtons();
    void updateInferButtonState();
    void updateModelResolutionLabels();
    void updateDepthFormatDisplay(const RobotDepthImageInfo& info);
    void clearDepthFormatDisplay();
    void persistProjectionSettings();
    QLineEdit* createIntrinsicsEdit();
    static double readEditDouble(const QLineEdit* edit, double fallback = 0.0);
    static void setEditDouble(QLineEdit* edit, double value);

    QString selectedImagePath_;
    QString selectedDepthPath_;
    QString loadedModelPath_;
    int modelInputWidth_ = 640;
    int modelInputHeight_ = 640;
    bool modelLoaded_ = false;
    bool loadingProjectionSettings_ = false;
    bool busy_ = false;
    bool inferenceCompleted_ = false;
    int detectionActiveCount_ = 0;
    int detectionTotalCount_ = 0;
    QPushButton* selectImageButton_ = nullptr;
    QPushButton* selectDepthButton_ = nullptr;
    QPushButton* loadModelButton_ = nullptr;
    QPushButton* inferButton_ = nullptr;
    QPushButton* viewResultsButton_ = nullptr;
    QDoubleSpinBox* confSpin_ = nullptr;
    QDoubleSpinBox* iouSpin_ = nullptr;
    QLineEdit* depthScaleEdit_ = nullptr;
    QLineEdit* fxEdit_ = nullptr;
    QLineEdit* fyEdit_ = nullptr;
    QLineEdit* cxEdit_ = nullptr;
    QLineEdit* cyEdit_ = nullptr;
    QLabel* statusLabel_ = nullptr;
    QLabel* imagePathLabel_ = nullptr;
    QLabel* imageFormatLabel_ = nullptr;
    QLabel* depthPathLabel_ = nullptr;
    QLabel* depthFormatLabel_ = nullptr;
    QLabel* depthHintLabel_ = nullptr;
    QLabel* imageResolutionLabel_ = nullptr;
    QLabel* modelPathLabel_ = nullptr;
    QLabel* modelWidthLabel_ = nullptr;
    QLabel* modelHeightLabel_ = nullptr;
};

#endif // _ROBOTHANDEYE_YOLO_SEG_PANEL_WIDGET_H_
