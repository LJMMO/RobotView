#ifndef _ROBOTCAMERACALIBRATION_YOLO_SEG_ENGINE_H_
#define _ROBOTCAMERACALIBRATION_YOLO_SEG_ENGINE_H_
#include "RobotExport.h"

#include "vision/RobotYoloSegTypes.h"

#include <QString>

#include <memory>
#include <mutex>
#include <vector>

class QImage;

struct ROBOTCAMERACALIBRATION_API RobotYoloSegEngineImpl;

class ROBOTCAMERACALIBRATION_API RobotYoloSegEngine
{
public:
    RobotYoloSegEngine();
    ~RobotYoloSegEngine();

    static int alignToStride(int value);

    bool queryDefaultModelInputSize(int& inputWidth, int& inputHeight, QString& errorMessage);
    bool queryModelInputSize(const QString& onnxPath, int& inputWidth, int& inputHeight, QString& errorMessage);
    int onnxTrainingInputWidth() const { return onnxStaticWidth_; }
    int onnxTrainingInputHeight() const { return onnxStaticHeight_; }
    QString loadedModelPath() const { return loadedModelPath_; }

    bool isSessionOpen() const;
    bool isPreparedFor(int inputWidth, int inputHeight) const;
    int modelInputWidth() const { return modelInputWidth_; }
    int modelInputHeight() const { return modelInputHeight_; }

    bool openModel(const QString& onnxPath, QString& errorMessage);
    bool openDefaultModel(QString& errorMessage);
    bool prepareForResolution(int inputWidth, int inputHeight, QString& errorMessage);
    bool ensureReadyForResolution(int inputWidth, int inputHeight, QString& errorMessage);
    bool loadModelAndPrepare(
        const QString& onnxPath,
        int inputWidth,
        int inputHeight,
        QString& errorMessage);

    bool inferFromFile(
        const QString& imagePath,
        const RobotYoloSegParams& params,
        RobotYoloSegResult& result,
        QString& errorMessage);

    static QImage toQImage(const cv::Mat& bgrImage);

    static bool renderAnnotatedImage(
        const cv::Mat& bgrImage,
        const std::vector<RobotYoloSegDetection>& detections,
        cv::Mat& annotatedBgr);

private:
    bool inferFromMat(
        const cv::Mat& bgrImage,
        const RobotYoloSegParams& params,
        RobotYoloSegResult& result,
        QString& errorMessage);

    bool runOrtProbe(QString& errorMessage);
    bool runOrtInference(
        const cv::Mat& blob,
        std::vector<cv::Mat>& outputs,
        QString& errorMessage);

    void buildClassNames(int classCount);
    void resetPreparedState();

    std::unique_ptr<RobotYoloSegEngineImpl> impl_;
    QString loadedModelPath_;
    int onnxStaticWidth_ = 0;
    int onnxStaticHeight_ = 0;
    bool prepared_ = false;
    int preparedWidth_ = 0;
    int preparedHeight_ = 0;
    int modelInputWidth_ = 640;
    int modelInputHeight_ = 640;
    int numClasses_ = 0;
    int maskDim_ = 32;
    std::vector<QString> classNames_;
    mutable std::mutex inferMutex_;
};

#endif // _ROBOTCAMERACALIBRATION_YOLO_SEG_ENGINE_H_
