#ifndef _ROBOTHANDEYE_MODULE_H_
#define _ROBOTHANDEYE_MODULE_H_
#include "RobotExport.h"

#include "ui/RobotWorkspaceModule.h"
#include "ui/RobotYoloSegPanelWidget.h"
#include "ui/RobotDepthColorAlignPanelWidget.h"

#include "calibration/RobotCalibrationSession.h"
#include "calibration/RobotDepthColorAlignSession.h"
#include "core/RobotColoredPointCloud.h"
#include "core/RobotTypes.h"
#include "model/RobotPointCloudFeatureBlock.h"
#include "model/RobotSceneModel.h"
#include "io/RobotCalibrationSettingsStore.h"
#include "vision/RobotYoloSegEngine.h"

#include <opencv2/imgcodecs.hpp>

#include <QImage>
#include <QMap>
#include <QString>
#include <QStringList>
#include <QPointer>
#include <QScrollArea>
#include <QWidget>

#include <vector>
#include <memory>

class ROBOTHANDEYECALIBRATION_API RobotDataManager;
struct RobotHandEyeCalibrationData;
class ROBOTPCL_API RobotPointCloudModel;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QPushButton;
class QRadioButton;
class QSpinBox;
class QStackedWidget;

// 手眼标定功能模块：提供标定中心页面（图像预览）与「手眼标定」停靠面板。
class ROBOTHANDEYECALIBRATION_API RobotHandEyeModule : public QWidget, public RobotWorkspaceModule
{
    Q_OBJECT

public:
    enum class PreviewMode
    {
        Calibration = 0,
        YoloSeg,
        DepthAlign
    };

    enum class AlignImageView
    {
        ColorCorners = 0,
        DepthPolygon,
        OverlayBefore,
        OverlayAfter
    };

    enum class YoloImageView
    {
        RgbSegmentation = 0,
        DepthSegmentation
    };

    explicit RobotHandEyeModule(QWidget* parent = nullptr);
    ~RobotHandEyeModule() override;

    // RobotWorkspaceModule
    QString moduleId() const override;
    QString title() const override;
    QWidget* centralWidget() override;
    QList<DockSpec> docks() const override;
    void setDataManager(RobotDataManager* manager) override;
    void setMessageBus(RobotMessageBus* bus) override;
    void activate() override;
    void initializeModule() override;
    void saveModuleSettings() override;
    void onDockActivated(const QString& dockId, bool active) override;
    void onDockDeactivated(const QString& dockId) override;
    void applyThemeToModule() override;
    bool saveToProject(RobotJunProjectWriter& writer, QString& errorMessage) override;
    bool loadFromProject(RobotJunProjectReader& reader, QString& errorMessage) override;
    void resetProjectData() override;

    // 初始化（外壳在 docks 接入后调用）。
    void initialize();

    // 嵌入三维预览中心区域的标定/推理图像视图（含缩放与翻页）。
    QWidget* imagePreviewWidget() const;
    // 标定/YOLO 图像是否已就绪（外壳接线后需主动同步，避免错过构造期信号）。
    bool isImagePreviewAvailable() const;

    // 左侧停靠标签是否为「手眼标定」（控制图像翻页按钮显示）。
    void setCalibrationDockActive(bool active);
    // 左侧停靠标签是否为「YOLO 分割」（多图模式下控制翻页）。
    void setYoloDockActive(bool active);
    void setDepthAlignDockActive(bool active);

public slots:
    void saveSettings();
    void loadSettings();
    void saveProject();
    void loadProject();
    void exportResult();

protected:
    bool eventFilter(QObject* watched, QEvent* event) override;

private slots:
    void onCalibrationTypeChanged();
    void onLoadImageMenu();
    void onLoadSingleImage();
    void onLoadImageFolder();
    void showPreviousImage();
    void showNextImage();
    void onDetectCorners();
    void onAddSample();
    void onShowSampleList();
    void onStartCalibration();
    void onEditImagePose();
    void onPoseBindingChanged();
    void onYoloImageSelected(const QString& imagePath);
    void onYoloFolderSelected(const QString& folderPath);
    void onYoloInputModeChanged(RobotYoloSegPanelWidget::InputMode mode);
    void onYoloLoadModelRequested();
    void onYoloInferRequested();
    void onYoloViewDetectionResults();
    void onYoloRecordFlangePoseRequested();
    void onYoloMergeWorkpieceCloudRequested();
    void onDepthAlignLoadFolder();
    void onDepthAlignAddPair();
    void onDepthAlignRecircle();
    void onDepthAlignSolveAndAlign();
    void onDepthAlignShowResult();
    void onDepthAlignExport();
    void onDepthAlignPoseSelected(int index);
    void onDepthAlignParametersChanged();

signals:
    // 标定/YOLO 图像是否可用（用于启用「显示图像/同时显示」）。
    void imagePreviewAvailableChanged(bool available);
    // YOLO 推理 + 深度图反投影生成的彩色点云（红=特征，绿=背景）。
    void yoloPointCloudModelReady(const std::shared_ptr<RobotPointCloudModel>& model);
    // 推理开始前清理三维视口中的点云。
    void yoloPointCloudClearRequested();

private:
    void setupCalibrationPanel();
    void showCalibrationPanelPage(int pageIndex);
    void setupYoloSegPanel();
    void setupDepthAlignPanel();
    void applyDepthAlignParametersFromPanel();
    void refreshDepthAlignPanel();
    void showDepthAlignPose(int index);
    void prepareAndShowDepthAlignPose(int index);
    void chooseDepthAlignPreview();
    void rebuildDepthAlignPreview();
    bool mapAlignPreviewClick(const QPoint& labelPos, cv::Point2f& imagePoint) const;
    void handleDepthAlignClick(const QPoint& labelPos, bool closePolygon);
    QString formatDepthAlignExtrinsics() const;
    QString depthAlignGuideText() const;
    QString resolvePairedDepthPath(const QString& rgbPath) const;
    QStringList collectYoloRgbImagesFromFolder(
        const QString& folderPath,
        QMap<QString, QString>& depthByRgb,
        QString& errorMessage) const;
    void loadYoloFolder(const QString& folderPath);
    bool loadYoloImageAtIndex(int index, bool emitPointCloud = true);
    void applyYoloInferenceResult(const QString& rgbPath, const RobotYoloSegResult& result);
    void restoreYoloCachedResultForCurrentImage(bool emitPointCloud = true);
    void runYoloBatchInference();
    void clearYoloMultiFolderState();
    void buildAndEmitYoloPointCloud(const RobotYoloSegResult& result);
    bool buildYoloCameraFrameCloud(
        const RobotYoloSegResult& result,
        const QString& depthPath,
        RobotColoredPointCloud& cloud,
        std::vector<RobotPointCloudFeatureBlock>& blocks,
        QString& errorMessage,
        int pixelStride = 1);
    void fuseYoloWorkpiecePointCloud();
    void loadYoloFolderPoseBindings(const QString& folderPath);
    void bindFanucPosesFromFolder(const QString& folderPath);
    bool loadFolderHandEyeCalibration(
        const QString& folderPath,
        RobotHandEyeCalibrationData& data,
        QString* errorMessage) const;
    void bindYoloFlangePose(const QString& rgbPath, const Pose6d& pose);
    bool findBoundFlangePose(const QString& rgbPath, Pose6d& pose) const;
    void updateYoloPoseBindingSummary();
    RobotYoloSegResult activeYoloResultForRgb(const QString& rgbPath) const;
    void buildYoloDepthSegPreview(const RobotYoloSegResult& result);
    void syncYoloDetectionState();
    void updateYoloPreviewViewControls();
    void setYoloImageView(YoloImageView view);
    void setupImageCentralPage();
    void syncUiFromSession();
    void updateTypeDescription();
    void updateStatus(const QString& message);
    void persistSamples();
    void loadPersistedSamples();
    void applyImportedSamples(CalibrationType type, const std::vector<RobotCalibrationSample>& samples);
    void updateImagePreview();
    void notifyImagePreviewAvailabilityChanged();
    void resetImageZoom();
    void onSettingsChanged();
    bool loadImageAtIndex(int index);
    void loadImagePathList(const QStringList& paths, int startIndex);
    void updateImageNavigationControls();
    QStringList collectImagesFromDirectory(const QString& directoryPath) const;
    bool isTextInputFocused() const;
    RobotCalibrationUiSettings collectSettingsFromUi() const;
    void applySettingsToUi(const RobotCalibrationUiSettings& settings);
    void restoreLastImage(const QString& filePath);
    void bindPoseToCurrentImage(const Pose6d& pose);
    void updatePosePanelForCurrentImage();
    void updatePoseDeltaLabel();
    void refreshDataManagerState();
    void setPoseSpinsEditable(bool editable);
    void persistCurrentImagePoseBindings();
    void loadGlobalImagePoseBindings();
    bool promptPoseForSingleImage(const QString& imagePath);

    CalibrationType currentCalibrationType() const;
    RobotEulerType currentRobotEulerType() const;
    BoardParams currentBoardParams() const;
    RobotCameraIntrinsics currentCameraIntrinsics() const;
    Pose6d currentRobotPose() const;
    void setRobotPose(const Pose6d& pose);
    void setRobotPoseDisplay(const Pose6d& pose);

    RobotCalibrationSession session_;
    RobotYoloSegEngine yoloEngine_;

    QMap<QString, Pose6d> imagePoseBindings_;
    QString currentImageFolderPath_;

    RobotDataManager* dataManager_ = nullptr;

    QPointer<QWidget> calibrationPanel_;
    QPointer<QStackedWidget> calibrationPanelStack_;
    QPointer<QPushButton> calibrationParamsPageButton_;
    QPointer<QPushButton> calibrationOperationPageButton_;
    QPointer<RobotYoloSegPanelWidget> yoloSegPanel_;
    QPointer<RobotDepthColorAlignPanelWidget> depthAlignPanel_;
    RobotDepthColorAlignSession depthAlignSession_;
    QPointer<QWidget> centralPlaceholder_;
    QPointer<QWidget> imagePage_;
    QLabel* imageLabel_ = nullptr;
    QLabel* cornerStatusLabel_ = nullptr;
    QLabel* imageIndexLabel_ = nullptr;
    QPointer<QScrollArea> imageScroll_;
    QPointer<QWidget> imageScrollViewport_;
    QLabel* typeDescriptionLabel_ = nullptr;
    QPushButton* prevImageButton_ = nullptr;
    QPushButton* nextImageButton_ = nullptr;
    QPushButton* yoloRgbViewButton_ = nullptr;
    QPushButton* yoloDepthViewButton_ = nullptr;
    QRadioButton* eyeInHandRadio_ = nullptr;
    QRadioButton* eyeToHandRadio_ = nullptr;
    QSpinBox* boardColsSpin_ = nullptr;
    QSpinBox* boardRowsSpin_ = nullptr;
    QDoubleSpinBox* squareSizeSpin_ = nullptr;
    QDoubleSpinBox* fxSpin_ = nullptr;
    QDoubleSpinBox* fySpin_ = nullptr;
    QDoubleSpinBox* cxSpin_ = nullptr;
    QDoubleSpinBox* cySpin_ = nullptr;
    QDoubleSpinBox* k1Spin_ = nullptr;
    QDoubleSpinBox* k2Spin_ = nullptr;
    QDoubleSpinBox* p1Spin_ = nullptr;
    QDoubleSpinBox* p2Spin_ = nullptr;
    QComboBox* robotEulerTypeCombo_ = nullptr;
    QDoubleSpinBox* poseXSpin_ = nullptr;
    QDoubleSpinBox* poseYSpin_ = nullptr;
    QDoubleSpinBox* poseZSpin_ = nullptr;
    QDoubleSpinBox* poseRxSpin_ = nullptr;
    QDoubleSpinBox* poseRySpin_ = nullptr;
    QDoubleSpinBox* poseRzSpin_ = nullptr;
    QLabel* poseBindingInfoLabel_ = nullptr;
    QLabel* poseDeltaLabel_ = nullptr;
    QPushButton* editImagePoseButton_ = nullptr;

    QString currentImagePath_;
    QStringList imagePaths_;
    int currentImageIndex_ = -1;
    QImage currentDisplayImage_;
    QImage currentAnnotatedImage_;
    std::vector<Point2d> currentCorners_;
    bool cornersDetected_ = false;
    bool loadingSettings_ = false;
    bool loadingPoseUi_ = false;
    bool poseEditingEnabled_ = false;
    double imageZoomFactor_ = 1.0;
    bool imagePreviewAvailable_ = false;
    bool calibrationDockActive_ = true;
    bool yoloDockActive_ = false;
    bool depthAlignDockActive_ = false;
    bool alignShowResult_ = false;
    AlignImageView alignImageView_ = AlignImageView::ColorCorners;
    QImage alignPreviewImage_;
    cv::Mat alignColorBgr_;
    cv::Mat alignDepthMm_;
    cv::Mat alignAlignedDepthMm_;
    std::vector<cv::Point2f> alignDraftPolygon_;
    bool yoloFusionRunning_ = false;

    PreviewMode previewMode_ = PreviewMode::Calibration;
    YoloImageView yoloImageView_ = YoloImageView::RgbSegmentation;
    QString yoloImagePath_;
    QImage yoloSourceImage_;
    QImage yoloAnnotatedImage_;
    QImage yoloDepthSegImage_;
    cv::Mat yoloSourceBgr_;
    RobotYoloSegResult yoloCurrentResult_;
    std::vector<RobotYoloSegDetection> yoloAllDetections_;
    std::vector<bool> yoloDetectionRemovedFlags_;

    QStringList yoloRgbPaths_;
    int yoloCurrentRgbIndex_ = -1;
    QString yoloFolderPath_;
    QMap<QString, QString> yoloDepthByRgb_;
    QMap<QString, RobotYoloSegResult> yoloResultCache_;
    QMap<QString, std::vector<RobotYoloSegDetection>> yoloAllDetectionsByRgb_;
    QMap<QString, std::vector<bool>> yoloDetectionFlagsByRgb_;
};

#endif // _ROBOTHANDEYE_MODULE_H_
