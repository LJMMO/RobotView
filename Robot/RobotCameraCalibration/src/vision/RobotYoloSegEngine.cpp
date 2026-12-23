#include "vision/RobotYoloSegEngine.h"

#include "vision/RobotColorImageLoader.h"

#include "app/RobotAppPaths.h"

#include <onnxruntime_cxx_api.h>

#include <opencv2/dnn.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <QFile>
#include <QImage>
#include <QRegularExpression>
#include <QTextStream>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>

namespace
{
    constexpr int kMaskDim = 32;

    cv::Mat loadImageMat(const QString& imagePath)
    {
        cv::Mat bgrImage;
        QString errorMessage;
        if (RobotColorImageLoader::loadBgrImage(imagePath, bgrImage, errorMessage))
        {
            return bgrImage;
        }
        return {};
    }

    float sigmoid(float value)
    {
        return 1.0f / (1.0f + std::exp(-value));
    }

    struct LetterboxInfo
    {
        float scale = 1.0f;
        int padLeft = 0;
        int padTop = 0;
        int contentWidth = 0;
        int contentHeight = 0;
        int inputWidth = 640;
        int inputHeight = 640;
    };

    cv::Mat letterbox(
        const cv::Mat& source,
        const cv::Size& targetSize,
        LetterboxInfo& info)
    {
        info.inputWidth = targetSize.width;
        info.inputHeight = targetSize.height;
        info.scale = std::min(
            static_cast<float>(targetSize.width) / static_cast<float>(source.cols),
            static_cast<float>(targetSize.height) / static_cast<float>(source.rows));
        const int newWidth = static_cast<int>(std::round(source.cols * info.scale));
        const int newHeight = static_cast<int>(std::round(source.rows * info.scale));
        info.contentWidth = newWidth;
        info.contentHeight = newHeight;
        info.padLeft = (targetSize.width - newWidth) / 2;
        info.padTop = (targetSize.height - newHeight) / 2;
        const int padRight = targetSize.width - newWidth - info.padLeft;
        const int padBottom = targetSize.height - newHeight - info.padTop;

        cv::Mat resized;
        cv::resize(source, resized, cv::Size(newWidth, newHeight));
        cv::Mat padded;
        cv::copyMakeBorder(
            resized,
            padded,
            info.padTop,
            padBottom,
            info.padLeft,
            padRight,
            cv::BORDER_CONSTANT,
            cv::Scalar(114, 114, 114));
        return padded;
    }

    cv::Rect clipRect(const cv::Rect& rect, const cv::Size& bounds)
    {
        const int x = std::max(0, rect.x);
        const int y = std::max(0, rect.y);
        const int right = std::min(bounds.width, rect.x + rect.width);
        const int bottom = std::min(bounds.height, rect.y + rect.height);
        return cv::Rect(x, y, std::max(0, right - x), std::max(0, bottom - y));
    }

    cv::Scalar colorForClass(int classId)
    {
        static const cv::Scalar palette[] = {
            {0, 255, 128},
            {255, 128, 0},
            {128, 0, 255},
            {0, 128, 255},
            {255, 0, 128},
            {128, 255, 0},
        };
        return palette[classId % (sizeof(palette) / sizeof(palette[0]))];
    }

    void renderAnnotatedImageImpl(
        const cv::Mat& bgrImage,
        const std::vector<RobotYoloSegDetection>& detections,
        cv::Mat& annotatedBgr)
    {
        if (bgrImage.empty())
        {
            annotatedBgr.release();
            return;
        }

        cv::Mat annotated = bgrImage.clone();
        cv::Mat overlay = cv::Mat::zeros(bgrImage.size(), CV_8UC3);
        std::vector<RobotBgrTextLabel> textLabels;
        textLabels.reserve(detections.size());

        for (const RobotYoloSegDetection& detection : detections)
        {
            const cv::Scalar color = colorForClass(detection.classId);
            if (!detection.mask.empty())
            {
                overlay.setTo(color, detection.mask);
            }

            if (detection.box.width > 0 && detection.box.height > 0)
            {
                cv::rectangle(annotated, detection.box, color, 2);
                RobotBgrTextLabel textLabel;
                textLabel.text = detection.className + QStringLiteral(" ") +
                    QString::number(detection.confidence, 'f', 2);
                textLabel.x = detection.box.x;
                textLabel.y = std::max(0, detection.box.y - 5);
                textLabel.bgrColor = color;
                textLabels.push_back(std::move(textLabel));
            }
        }

        cv::addWeighted(annotated, 0.65, overlay, 0.35, 0.0, annotatedBgr);
        RobotColorImageLoader::drawUtf8LabelsOnBgr(annotatedBgr, textLabels);
    }

    QStringList fallbackClassNames(int classCount)
    {
        QStringList names;
        for (int index = 0; index < classCount; ++index)
        {
            names << QStringLiteral("class%1").arg(index);
        }
        return names;
    }

    QStringList parseInlineYamlList(const QString& value)
    {
        QStringList names;
        QString trimmed = value.trimmed();
        if (!trimmed.startsWith('[') || !trimmed.endsWith(']'))
        {
            return names;
        }

        trimmed = trimmed.mid(1, trimmed.length() - 2);
        for (const QString& part : trimmed.split(',', Qt::SkipEmptyParts))
        {
            QString item = part.trimmed();
            if ((item.startsWith('\'') && item.endsWith('\'')) ||
                (item.startsWith('"') && item.endsWith('"')))
            {
                item = item.mid(1, item.length() - 2);
            }
            if (!item.isEmpty())
            {
                names << item;
            }
        }
        return names;
    }

    QStringList loadClassNamesFromDatasetYaml(const QString& filePath, int classCount)
    {
        QFile file(filePath);
        if (!file.open(QIODevice::ReadOnly | QIODevice::Text))
        {
            return fallbackClassNames(classCount);
        }

        QStringList names;
        for (int index = 0; index < classCount; ++index)
        {
            names << QString();
        }

        bool inNamesSection = false;
        int nextListIndex = 0;
        static const QRegularExpression indexedNameRe(QStringLiteral(R"(^(\d+)\s*:\s*(.+)$)"));
        static const QRegularExpression listItemRe(QStringLiteral(R"(^-\s+(.+)$)"));

        while (!file.atEnd())
        {
            QString line = QString::fromUtf8(file.readLine());
            const int commentPos = line.indexOf('#');
            if (commentPos >= 0)
            {
                line = line.left(commentPos);
            }
            line = line.trimmed();
            if (line.isEmpty())
            {
                continue;
            }

            if (line.startsWith(QStringLiteral("names:")))
            {
                inNamesSection = true;
                nextListIndex = 0;
                const QString inlineList = line.mid(QStringLiteral("names:").size()).trimmed();
                if (!inlineList.isEmpty())
                {
                    const QStringList inlineNames = parseInlineYamlList(inlineList);
                    for (int index = 0; index < inlineNames.size() && index < classCount; ++index)
                    {
                        names[index] = inlineNames[index];
                    }
                    if (!inlineNames.isEmpty())
                    {
                        inNamesSection = false;
                    }
                }
                continue;
            }

            if (!inNamesSection)
            {
                continue;
            }

            const QRegularExpressionMatch listMatch = listItemRe.match(line);
            if (listMatch.hasMatch())
            {
                if (nextListIndex < classCount)
                {
                    names[nextListIndex++] = listMatch.captured(1).trimmed();
                }
                continue;
            }

            const QRegularExpressionMatch indexedMatch = indexedNameRe.match(line);
            if (indexedMatch.hasMatch())
            {
                const int index = indexedMatch.captured(1).toInt();
                if (index >= 0 && index < classCount)
                {
                    names[index] = indexedMatch.captured(2).trimmed();
                }
                continue;
            }

            break;
        }

        int filledCount = 0;
        for (int index = 0; index < classCount; ++index)
        {
            if (!names[index].isEmpty())
            {
                ++filledCount;
            }
        }
        if (filledCount == 0)
        {
            return fallbackClassNames(classCount);
        }

        for (int index = 0; index < classCount; ++index)
        {
            if (names[index].isEmpty())
            {
                names[index] = QStringLiteral("class%1").arg(index);
            }
        }
        return names;
    }

    cv::Mat copyTensorToMat(const Ort::Value& value)
    {
        const Ort::TensorTypeAndShapeInfo info = value.GetTensorTypeAndShapeInfo();
        const std::vector<int64_t> shape = info.GetShape();
        const float* data = value.GetTensorData<float>();
        const size_t elementCount = info.GetElementCount();

        cv::Mat mat;
        if (shape.size() == 3)
        {
            const int sizes[] = {
                static_cast<int>(shape[0]),
                static_cast<int>(shape[1]),
                static_cast<int>(shape[2])};
            mat = cv::Mat(3, sizes, CV_32F);
        }
        else if (shape.size() == 4)
        {
            const int sizes[] = {
                static_cast<int>(shape[0]),
                static_cast<int>(shape[1]),
                static_cast<int>(shape[2]),
                static_cast<int>(shape[3])};
            mat = cv::Mat(4, sizes, CV_32F);
        }
        else
        {
            return {};
        }

        std::memcpy(mat.ptr<float>(), data, elementCount * sizeof(float));
        return mat;
    }
}

struct RobotYoloSegEngineImpl
{
    Ort::Env env{ORT_LOGGING_LEVEL_WARNING, "RobotYoloSeg"};
    std::unique_ptr<Ort::Session> session;
    std::vector<std::string> inputNames;
    std::vector<std::string> outputNames;
    std::vector<const char*> inputNamePtrs;
    std::vector<const char*> outputNamePtrs;
};

RobotYoloSegEngine::RobotYoloSegEngine()
    : impl_(std::make_unique<RobotYoloSegEngineImpl>())
{
}

RobotYoloSegEngine::~RobotYoloSegEngine() = default;

bool RobotYoloSegEngine::isSessionOpen() const
{
    return impl_ && impl_->session != nullptr;
}

bool RobotYoloSegEngine::isPreparedFor(int inputWidth, int inputHeight) const
{
    return prepared_ &&
        preparedWidth_ == inputWidth &&
        preparedHeight_ == inputHeight;
}

void RobotYoloSegEngine::resetPreparedState()
{
    prepared_ = false;
    preparedWidth_ = 0;
    preparedHeight_ = 0;
    numClasses_ = 0;
}

int RobotYoloSegEngine::alignToStride(int value)
{
    constexpr int kStride = 32;
    return std::max(kStride, ((value + kStride - 1) / kStride) * kStride);
}

bool RobotYoloSegEngine::queryDefaultModelInputSize(
    int& inputWidth,
    int& inputHeight,
    QString& errorMessage)
{
    std::lock_guard<std::mutex> lock(inferMutex_);
    errorMessage.clear();
    inputWidth = 0;
    inputHeight = 0;

    if (!openDefaultModel(errorMessage))
    {
        return false;
    }

    if (onnxStaticWidth_ <= 0 || onnxStaticHeight_ <= 0)
    {
        errorMessage = QStringLiteral("ONNX 模型未包含固定训练输入尺寸");
        return false;
    }

    inputWidth = onnxStaticWidth_;
    inputHeight = onnxStaticHeight_;
    return true;
}

bool RobotYoloSegEngine::queryModelInputSize(
    const QString& onnxPath,
    int& inputWidth,
    int& inputHeight,
    QString& errorMessage)
{
    std::lock_guard<std::mutex> lock(inferMutex_);
    errorMessage.clear();
    inputWidth = 0;
    inputHeight = 0;

    if (!openModel(onnxPath, errorMessage))
    {
        return false;
    }

    if (onnxStaticWidth_ <= 0 || onnxStaticHeight_ <= 0)
    {
        errorMessage = QStringLiteral("ONNX 模型未包含固定训练输入尺寸");
        return false;
    }

    inputWidth = onnxStaticWidth_;
    inputHeight = onnxStaticHeight_;
    return true;
}

bool RobotYoloSegEngine::runOrtInference(
    const cv::Mat& blob,
    std::vector<cv::Mat>& outputs,
    QString& errorMessage)
{
    outputs.clear();
    if (!impl_ || !impl_->session || impl_->inputNamePtrs.empty() || impl_->outputNamePtrs.empty())
    {
        errorMessage = QStringLiteral("ONNX Runtime 会话未初始化");
        return false;
    }

    if (blob.dims != 4 || blob.type() != CV_32F)
    {
        errorMessage = QStringLiteral("推理输入张量格式无效");
        return false;
    }

    const int64_t inputShape[] = {
        blob.size[0],
        blob.size[1],
        blob.size[2],
        blob.size[3]};
    const size_t inputElementCount = static_cast<size_t>(blob.total());

    try
    {
        Ort::MemoryInfo memoryInfo = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
        Ort::Value inputTensor = Ort::Value::CreateTensor<float>(
            memoryInfo,
            const_cast<float*>(blob.ptr<float>()),
            inputElementCount,
            inputShape,
            4);

        std::vector<Ort::Value> outputTensors = impl_->session->Run(
            Ort::RunOptions{nullptr},
            impl_->inputNamePtrs.data(),
            &inputTensor,
            impl_->inputNamePtrs.size(),
            impl_->outputNamePtrs.data(),
            impl_->outputNamePtrs.size());

        outputs.reserve(outputTensors.size());
        for (const Ort::Value& outputTensor : outputTensors)
        {
            cv::Mat outputMat = copyTensorToMat(outputTensor);
            if (outputMat.empty())
            {
                errorMessage = QStringLiteral("ONNX 输出张量维度不受支持");
                return false;
            }
            outputs.push_back(std::move(outputMat));
        }
    }
    catch (const Ort::Exception& exception)
    {
        errorMessage = QString::fromUtf8(exception.what());
        return false;
    }

    return !outputs.empty();
}

bool RobotYoloSegEngine::runOrtProbe(QString& errorMessage)
{
    cv::Mat probe = cv::Mat::zeros(modelInputHeight_, modelInputWidth_, CV_8UC3);
    cv::Mat blob = cv::dnn::blobFromImage(
        probe,
        1.0 / 255.0,
        cv::Size(modelInputWidth_, modelInputHeight_),
        cv::Scalar(),
        true,
        false);

    std::vector<cv::Mat> outputs;
    if (!runOrtInference(blob, outputs, errorMessage))
    {
        return false;
    }

    if (outputs.empty() || outputs[0].dims < 3)
    {
        errorMessage = QStringLiteral("ONNX 输出格式无效");
        return false;
    }

    const int channels = outputs[0].size[1];
    if (channels <= 4 + kMaskDim)
    {
        errorMessage = QStringLiteral("ONNX 输出通道数异常: %1").arg(channels);
        return false;
    }

    numClasses_ = channels - 4 - kMaskDim;
    buildClassNames(numClasses_);
    return true;
}

bool RobotYoloSegEngine::openModel(const QString& onnxPath, QString& errorMessage)
{
    errorMessage.clear();

    if (!impl_)
    {
        impl_ = std::make_unique<RobotYoloSegEngineImpl>();
    }

    if (isSessionOpen() && loadedModelPath_ == onnxPath)
    {
        return true;
    }

    resetPreparedState();
    loadedModelPath_.clear();
    onnxStaticWidth_ = 0;
    onnxStaticHeight_ = 0;

    impl_->session.reset();
    impl_->inputNames.clear();
    impl_->outputNames.clear();
    impl_->inputNamePtrs.clear();
    impl_->outputNamePtrs.clear();

    if (!QFile::exists(onnxPath))
    {
        errorMessage = QStringLiteral("未找到 ONNX 模型: %1").arg(onnxPath);
        return false;
    }

    try
    {
        Ort::SessionOptions sessionOptions;
        sessionOptions.SetIntraOpNumThreads(1);
        sessionOptions.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);

        const std::wstring modelPath = onnxPath.toStdWString();
        impl_->session = std::make_unique<Ort::Session>(impl_->env, modelPath.c_str(), sessionOptions);

        Ort::AllocatorWithDefaultOptions allocator;
        const size_t inputCount = impl_->session->GetInputCount();
        const size_t outputCount = impl_->session->GetOutputCount();

        for (size_t index = 0; index < inputCount; ++index)
        {
            impl_->inputNames.push_back(impl_->session->GetInputNameAllocated(index, allocator).get());
        }
        for (size_t index = 0; index < outputCount; ++index)
        {
            impl_->outputNames.push_back(impl_->session->GetOutputNameAllocated(index, allocator).get());
        }

        for (const std::string& name : impl_->inputNames)
        {
            impl_->inputNamePtrs.push_back(name.c_str());
        }
        for (const std::string& name : impl_->outputNames)
        {
            impl_->outputNamePtrs.push_back(name.c_str());
        }

        const std::vector<int64_t> inputShape = impl_->session->GetInputTypeInfo(0)
            .GetTensorTypeAndShapeInfo()
            .GetShape();
        if (inputShape.size() == 4)
        {
            if (inputShape[2] > 0)
            {
                onnxStaticHeight_ = static_cast<int>(inputShape[2]);
            }
            if (inputShape[3] > 0)
            {
                onnxStaticWidth_ = static_cast<int>(inputShape[3]);
            }
        }
    }
    catch (const Ort::Exception& exception)
    {
        errorMessage = QString::fromUtf8(exception.what());
        impl_->session.reset();
        return false;
    }

    loadedModelPath_ = onnxPath;
    return true;
}

bool RobotYoloSegEngine::openDefaultModel(QString& errorMessage)
{
    return openModel(RobotAppPaths::yoloSegModelPath(), errorMessage);
}

bool RobotYoloSegEngine::prepareForResolution(int inputWidth, int inputHeight, QString& errorMessage)
{
    errorMessage.clear();

    if (inputWidth <= 0 || inputHeight <= 0)
    {
        errorMessage = QStringLiteral("无效图像分辨率: %1×%2").arg(inputWidth).arg(inputHeight);
        return false;
    }

    if (isPreparedFor(inputWidth, inputHeight))
    {
        return true;
    }

    if (!isSessionOpen())
    {
        errorMessage = QStringLiteral("ONNX 会话未打开");
        return false;
    }

    if (onnxStaticWidth_ > 0 && onnxStaticHeight_ > 0 &&
        (inputWidth != onnxStaticWidth_ || inputHeight != onnxStaticHeight_))
    {
        errorMessage = QStringLiteral("模型分辨率必须为 ONNX 训练尺寸 %1×%2")
            .arg(onnxStaticWidth_)
            .arg(onnxStaticHeight_);
        return false;
    }

    if (inputWidth % 32 != 0 || inputHeight % 32 != 0)
    {
        errorMessage = QStringLiteral("模型分辨率必须为 32 的倍数");
        return false;
    }

    resetPreparedState();
    modelInputWidth_ = inputWidth;
    modelInputHeight_ = inputHeight;

    if (!runOrtProbe(errorMessage))
    {
        return false;
    }

    preparedWidth_ = inputWidth;
    preparedHeight_ = inputHeight;
    prepared_ = true;
    return true;
}

bool RobotYoloSegEngine::ensureReadyForResolution(
    int inputWidth,
    int inputHeight,
    QString& errorMessage)
{
    std::lock_guard<std::mutex> lock(inferMutex_);
    errorMessage.clear();

    if (isPreparedFor(inputWidth, inputHeight))
    {
        return true;
    }

    if (!isSessionOpen())
    {
        errorMessage = QStringLiteral("请先选择并加载 ONNX 模型");
        return false;
    }

    return prepareForResolution(inputWidth, inputHeight, errorMessage);
}

bool RobotYoloSegEngine::loadModelAndPrepare(
    const QString& onnxPath,
    int inputWidth,
    int inputHeight,
    QString& errorMessage)
{
    std::lock_guard<std::mutex> lock(inferMutex_);
    errorMessage.clear();

    if (!openModel(onnxPath, errorMessage))
    {
        return false;
    }

    return prepareForResolution(inputWidth, inputHeight, errorMessage);
}

void RobotYoloSegEngine::buildClassNames(int classCount)
{
    classNames_.clear();
    const QStringList names = loadClassNamesFromDatasetYaml(RobotAppPaths::yoloDatasetYamlPath(), classCount);
    classNames_.reserve(names.size());
    for (const QString& name : names)
    {
        classNames_.push_back(name);
    }
}

bool RobotYoloSegEngine::inferFromFile(
    const QString& imagePath,
    const RobotYoloSegParams& params,
    RobotYoloSegResult& result,
    QString& errorMessage)
{
    std::lock_guard<std::mutex> lock(inferMutex_);
    errorMessage.clear();
    result = RobotYoloSegResult();

    if (!prepared_)
    {
        errorMessage = QStringLiteral("模型未加载，请先选择并加载 ONNX 模型");
        return false;
    }

    const cv::Mat image = loadImageMat(imagePath);
    if (image.empty())
    {
        errorMessage = QStringLiteral("无法读取图像: %1").arg(imagePath);
        return false;
    }

    try
    {
        return inferFromMat(image, params, result, errorMessage);
    }
    catch (const cv::Exception& exception)
    {
        errorMessage = QString::fromUtf8(exception.what());
        return false;
    }
    catch (const std::exception& exception)
    {
        errorMessage = QString::fromUtf8(exception.what());
        return false;
    }
    catch (...)
    {
        errorMessage = QStringLiteral("推理发生未知异常");
        return false;
    }
}

bool RobotYoloSegEngine::inferFromMat(
    const cv::Mat& bgrImage,
    const RobotYoloSegParams& params,
    RobotYoloSegResult& result,
    QString& errorMessage)
{
    errorMessage.clear();
    result = RobotYoloSegResult();

    LetterboxInfo letterboxInfo;
    const cv::Mat padded = letterbox(
        bgrImage,
        cv::Size(modelInputWidth_, modelInputHeight_),
        letterboxInfo);

    cv::Mat blob = cv::dnn::blobFromImage(
        padded,
        1.0 / 255.0,
        cv::Size(modelInputWidth_, modelInputHeight_),
        cv::Scalar(),
        true,
        false);

    std::vector<cv::Mat> outputs;
    if (!runOrtInference(blob, outputs, errorMessage))
    {
        return false;
    }
    if (outputs.size() < 2)
    {
        errorMessage = QStringLiteral("ONNX 推理输出不足");
        return false;
    }

    cv::Mat detectionOutput = outputs[0];
    cv::Mat protoOutput = outputs[1];
    if (detectionOutput.dims != 3 || protoOutput.dims != 4)
    {
        errorMessage = QStringLiteral("YOLO 分割输出维度不匹配");
        return false;
    }

    const int channels = detectionOutput.size[1];
    const int anchors = detectionOutput.size[2];
    const int classCount = channels - 4 - kMaskDim;
    if (classCount <= 0)
    {
        errorMessage = QStringLiteral("无法解析类别数");
        return false;
    }

    numClasses_ = classCount;
    if (classNames_.size() != static_cast<size_t>(classCount))
    {
        buildClassNames(classCount);
    }

    const float* detData = detectionOutput.ptr<float>();
    std::vector<cv::Rect> boxes;
    std::vector<float> confidences;
    std::vector<int> classIds;
    std::vector<std::vector<float>> coeffList;

    for (int anchor = 0; anchor < anchors; ++anchor)
    {
        int bestClass = -1;
        float bestScore = 0.0f;
        for (int classIndex = 0; classIndex < classCount; ++classIndex)
        {
            const float score = detData[(4 + classIndex) * anchors + anchor];
            if (score > bestScore)
            {
                bestScore = score;
                bestClass = classIndex;
            }
        }

        if (bestClass < 0 || bestScore < params.confThreshold)
        {
            continue;
        }

        const float cx = detData[0 * anchors + anchor];
        const float cy = detData[1 * anchors + anchor];
        const float width = detData[2 * anchors + anchor];
        const float height = detData[3 * anchors + anchor];

        const float x = (cx - width * 0.5f - static_cast<float>(letterboxInfo.padLeft)) / letterboxInfo.scale;
        const float y = (cy - height * 0.5f - static_cast<float>(letterboxInfo.padTop)) / letterboxInfo.scale;
        const float w = width / letterboxInfo.scale;
        const float h = height / letterboxInfo.scale;

        cv::Rect box(
            static_cast<int>(std::round(x)),
            static_cast<int>(std::round(y)),
            static_cast<int>(std::round(w)),
            static_cast<int>(std::round(h)));
        box = clipRect(box, bgrImage.size());
        if (box.width <= 0 || box.height <= 0)
        {
            continue;
        }

        std::vector<float> coeffs(kMaskDim);
        for (int maskIndex = 0; maskIndex < kMaskDim; ++maskIndex)
        {
            coeffs[maskIndex] = detData[(4 + classCount + maskIndex) * anchors + anchor];
        }

        boxes.push_back(box);
        confidences.push_back(bestScore);
        classIds.push_back(bestClass);
        coeffList.push_back(std::move(coeffs));
    }

    const int maskProtoHeight = protoOutput.size[2];
    const int maskProtoWidth = protoOutput.size[3];
    const int maskProtoElements = maskProtoHeight * maskProtoWidth;
    if (maskProtoHeight <= 0 || maskProtoWidth <= 0 || protoOutput.size[1] != kMaskDim)
    {
        errorMessage = QStringLiteral("YOLO 分割 mask 原型尺寸无效: %1×%2")
            .arg(maskProtoWidth)
            .arg(maskProtoHeight);
        return false;
    }

    std::vector<int> keepIndices;
    cv::dnn::NMSBoxes(boxes, confidences, params.confThreshold, params.iouThreshold, keepIndices);

    cv::Mat proto = protoOutput.reshape(1, {kMaskDim, maskProtoElements});

    for (int keepIndex : keepIndices)
    {
        RobotYoloSegDetection detection;
        detection.classId = classIds[keepIndex];
        detection.confidence = confidences[keepIndex];
        detection.box = boxes[keepIndex];
        detection.className = (detection.classId >= 0 &&
            detection.classId < static_cast<int>(classNames_.size()))
            ? classNames_[detection.classId]
            : QStringLiteral("class%1").arg(detection.classId);

        cv::Mat coeffMat(1, kMaskDim, CV_32F, coeffList[keepIndex].data());
        cv::Mat maskFlat = coeffMat * proto;
        cv::Mat maskProb(1, maskProtoElements, CV_32F);
        for (int index = 0; index < maskFlat.cols; ++index)
        {
            maskProb.at<float>(0, index) = sigmoid(maskFlat.at<float>(0, index));
        }
        cv::Mat maskSmall = maskProb.reshape(1, maskProtoHeight);

        cv::Mat maskInputSize;
        cv::resize(maskSmall, maskInputSize, cv::Size(modelInputWidth_, modelInputHeight_));
        const cv::Rect cropRect(
            letterboxInfo.padLeft,
            letterboxInfo.padTop,
            letterboxInfo.contentWidth,
            letterboxInfo.contentHeight);
        const cv::Rect safeCrop = clipRect(cropRect, maskInputSize.size());
        if (safeCrop.width <= 0 || safeCrop.height <= 0)
        {
            continue;
        }

        cv::Mat maskCrop = maskInputSize(safeCrop);
        cv::Mat maskFull;
        cv::resize(maskCrop, maskFull, bgrImage.size());

        cv::Mat binaryMask;
        cv::threshold(maskFull, binaryMask, 0.5, 255.0, cv::THRESH_BINARY);
        binaryMask.convertTo(binaryMask, CV_8UC1);

        cv::Mat instanceMask = cv::Mat::zeros(bgrImage.size(), CV_8UC1);
        const cv::Rect safeBox = clipRect(detection.box, binaryMask.size());
        if (safeBox.width <= 0 || safeBox.height <= 0)
        {
            continue;
        }

        cv::Mat boxMask = binaryMask(safeBox);
        boxMask.copyTo(instanceMask(safeBox));
        detection.box = safeBox;
        detection.mask = instanceMask.clone();

        result.detections.push_back(std::move(detection));
    }

    renderAnnotatedImageImpl(bgrImage, result.detections, result.annotatedBgr);
    result.success = true;
    return true;
}

bool RobotYoloSegEngine::renderAnnotatedImage(
    const cv::Mat& bgrImage,
    const std::vector<RobotYoloSegDetection>& detections,
    cv::Mat& annotatedBgr)
{
    if (bgrImage.empty())
    {
        annotatedBgr.release();
        return false;
    }

    renderAnnotatedImageImpl(bgrImage, detections, annotatedBgr);
    return !annotatedBgr.empty();
}

QImage RobotYoloSegEngine::toQImage(const cv::Mat& bgrImage)
{
    return RobotColorImageLoader::toQImage(bgrImage);
}
