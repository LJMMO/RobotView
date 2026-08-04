#include "calibration/RobotHandEyeEngine.h"

#include "handeye/RobotChessboardDetector.h"
#include "handeye/RobotHandEyeTypes.h"
#include "handeye/RobotPose3D.h"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <QFile>
#include <QFileInfo>
#include <QImage>
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <vector>

namespace
{
    handeye::RobotCalibBoardConfig buildBoardConfig(const BoardParams& board)
    {
        handeye::RobotCalibBoardConfig config;
        config.pattern = handeye::CalibPattern::Chessboard;
        config.cols = board.innerCornerCols();
        config.rows = board.innerCornerRows();
        config.squareSizeMm = board.squareSizeMm;
        return config;
    }

    cv::Mat loadImageMat(const QString& imagePath)
    {
        QFile file(imagePath);
        if (!file.open(QIODevice::ReadOnly))
        {
            return {};
        }

        const QByteArray bytes = file.readAll();
        if (bytes.isEmpty())
        {
            return {};
        }

        std::vector<uchar> buffer(bytes.begin(), bytes.end());
        cv::Mat image = cv::imdecode(buffer, cv::IMREAD_COLOR);
        if (!image.empty())
        {
            return image;
        }

        return cv::imread(imagePath.toLocal8Bit().constData(), cv::IMREAD_COLOR);
    }

    cv::Mat loadImageMat(const QImage& image)
    {
        if (image.isNull())
        {
            return {};
        }

        QImage rgb = image.convertToFormat(QImage::Format_RGB888);
        cv::Mat mat(rgb.height(), rgb.width(), CV_8UC3, const_cast<uchar*>(rgb.bits()), rgb.bytesPerLine());
        cv::Mat bgr;
        cv::cvtColor(mat, bgr, cv::COLOR_RGB2BGR);
        return bgr.clone();
    }

    cv::Mat buildCameraMatrix(const RobotCameraIntrinsics& intrinsics)
    {
        cv::Mat matrix = cv::Mat::eye(3, 3, CV_64F);
        matrix.at<double>(0, 0) = intrinsics.fx;
        matrix.at<double>(1, 1) = intrinsics.fy;
        matrix.at<double>(0, 2) = intrinsics.cx;
        matrix.at<double>(1, 2) = intrinsics.cy;
        return matrix;
    }

    cv::Mat buildDistortion(const RobotCameraIntrinsics& intrinsics)
    {
        return (cv::Mat_<double>(5, 1) << intrinsics.k1, intrinsics.k2, intrinsics.p1, intrinsics.p2, 0.0);
    }

    QImage matToQImage(const cv::Mat& image)
    {
        if (image.empty())
        {
            return {};
        }

        cv::Mat rgb;
        if (image.channels() == 1)
        {
            cv::cvtColor(image, rgb, cv::COLOR_GRAY2RGB);
        }
        else if (image.channels() == 3)
        {
            cv::cvtColor(image, rgb, cv::COLOR_BGR2RGB);
        }
        else
        {
            rgb = image.clone();
        }

        return QImage(
            rgb.data,
            rgb.cols,
            rgb.rows,
            static_cast<int>(rgb.step),
            QImage::Format_RGB888).copy();
    }

    void mapRobotEulerType(
        RobotEulerType type,
        handeye::RPY::RPYType& rpyType,
        handeye::RPY::ReferenceType& refType)
    {
        refType = handeye::RPY::ReferenceType::EXTRINSIC;
        switch (type)
        {
        case RobotEulerType::DynamicRxRyRz:
            rpyType = handeye::RPY::RPYType::XYZ;
            refType = handeye::RPY::ReferenceType::INTRINSIC;
            break;
        case RobotEulerType::FixedRxRzRy:
            rpyType = handeye::RPY::RPYType::XZY;
            break;
        case RobotEulerType::DynamicRxRzRy:
            rpyType = handeye::RPY::RPYType::XZY;
            refType = handeye::RPY::ReferenceType::INTRINSIC;
            break;
        case RobotEulerType::FixedRyRxRz:
            rpyType = handeye::RPY::RPYType::YXZ;
            break;
        case RobotEulerType::DynamicRyRxRz:
            rpyType = handeye::RPY::RPYType::YXZ;
            refType = handeye::RPY::ReferenceType::INTRINSIC;
            break;
        case RobotEulerType::FixedRyRzRx:
            rpyType = handeye::RPY::RPYType::YZX;
            break;
        case RobotEulerType::DynamicRyRzRx:
            rpyType = handeye::RPY::RPYType::YZX;
            refType = handeye::RPY::ReferenceType::INTRINSIC;
            break;
        case RobotEulerType::FixedRzRxRy:
            rpyType = handeye::RPY::RPYType::ZXY;
            break;
        case RobotEulerType::DynamicRzRxRy:
            rpyType = handeye::RPY::RPYType::ZXY;
            refType = handeye::RPY::ReferenceType::INTRINSIC;
            break;
        case RobotEulerType::FixedRzRyRx:
            rpyType = handeye::RPY::RPYType::ZYX;
            break;
        case RobotEulerType::DynamicRzRyRx:
            rpyType = handeye::RPY::RPYType::ZYX;
            refType = handeye::RPY::ReferenceType::INTRINSIC;
            break;
        case RobotEulerType::RotationVector:
            rpyType = handeye::RPY::RPYType::ROT_VECTOR;
            break;
        case RobotEulerType::FixedRxRyRz:
        default:
            rpyType = handeye::RPY::RPYType::XYZ;
            break;
        }
    }

    handeye::RobotPose3D toRobotPose(const Pose6d& pose, RobotEulerType eulerType)
    {
        handeye::RPY::RPYType rpyType = handeye::RPY::RPYType::XYZ;
        handeye::RPY::ReferenceType refType = handeye::RPY::ReferenceType::EXTRINSIC;
        mapRobotEulerType(eulerType, rpyType, refType);
        const handeye::RPY rpy(pose.rx, pose.ry, pose.rz, rpyType, refType);
        return handeye::RobotPose3D(handeye::Vector3D(pose.x, pose.y, pose.z), rpy);
    }

    void summarizeSampleErrors(const std::vector<double>& sampleErrors, double& meanError, double& maxError)
    {
        meanError = 0.0;
        maxError = 0.0;
        if (sampleErrors.empty())
        {
            return;
        }

        for (double error : sampleErrors)
        {
            meanError += error;
            maxError = std::max(maxError, error);
        }
        meanError /= static_cast<double>(sampleErrors.size());
    }

    bool posesNearlyEqual(const Pose6d& a, const Pose6d& b, double epsilon = 0.05)
    {
        return std::abs(a.x - b.x) < epsilon &&
               std::abs(a.y - b.y) < epsilon &&
               std::abs(a.z - b.z) < epsilon &&
               std::abs(a.rx - b.rx) < epsilon &&
               std::abs(a.ry - b.ry) < epsilon &&
               std::abs(a.rz - b.rz) < epsilon;
    }

    Eigen::Matrix3d rotationFromSample(const RobotCalibrationSample& sample, RobotEulerType eulerType)
    {
        handeye::RPY::RPYType rpyType = handeye::RPY::RPYType::XYZ;
        handeye::RPY::ReferenceType refType = handeye::RPY::ReferenceType::EXTRINSIC;
        mapRobotEulerType(eulerType, rpyType, refType);
        const handeye::RPY rpy(sample.robotPose.rx, sample.robotPose.ry, sample.robotPose.rz, rpyType, refType);
        return handeye::RPY::fromRPY(rpy, rpyType, refType).eigen();
    }

    double rotationAngleDeg(const Eigen::Matrix3d& rotation)
    {
        const Eigen::AngleAxisd axis(rotation);
        return axis.angle() * 180.0 / 3.14159265358979323846;
    }

    struct SampleValidationResult
    {
        QString error;
        QStringList logs;
    };

    void appendCalibrateLog(RobotHandEyeEngine::CalibrateResult& result, const QString& line)
    {
        result.logLines.append(line);
    }

    SampleValidationResult analyzeCalibrationSamples(
        const std::vector<RobotCalibrationSample>& samples,
        RobotEulerType eulerType)
    {
        SampleValidationResult diagnostics;
        auto log = [&diagnostics](const QString& line) {
            diagnostics.logs.append(line);
        };

        int totalCount = static_cast<int>(samples.size());
        int validCount = 0;
        int invalidCornerCount = 0;
        int invalidPoseCount = 0;
        for (const auto& sample : samples)
        {
            if (sample.cornersValid && sample.poseValid)
            {
                ++validCount;
            }
            else if (!sample.cornersValid)
            {
                ++invalidCornerCount;
            }
            else if (!sample.poseValid)
            {
                ++invalidPoseCount;
            }
        }

        log(QStringLiteral("[2/5 样本校验] 总样本=%1, 有效=%2, 角点无效=%3, 位姿无效=%4")
                .arg(totalCount)
                .arg(validCount)
                .arg(invalidCornerCount)
                .arg(invalidPoseCount));

        std::vector<const RobotCalibrationSample*> validSamples;
        validSamples.reserve(samples.size());
        for (const auto& sample : samples)
        {
            if (sample.cornersValid && sample.poseValid)
            {
                validSamples.push_back(&sample);
            }
        }

        if (validSamples.size() < 5)
        {
            diagnostics.error = QStringLiteral("有效样本不足 5 组，无法执行手眼标定。");
            log(QStringLiteral("[2/5 样本校验] 失败: %1").arg(diagnostics.error));
            return diagnostics;
        }

        int duplicateCount = 0;
        for (size_t i = 0; i < validSamples.size(); ++i)
        {
            for (size_t j = i + 1; j < validSamples.size(); ++j)
            {
                if (posesNearlyEqual(validSamples[i]->robotPose, validSamples[j]->robotPose))
                {
                    ++duplicateCount;
                    log(QStringLiteral("[2/5 样本校验] 重复位姿: 样本 %1 与样本 %2")
                            .arg(validSamples[i]->id)
                            .arg(validSamples[j]->id));
                }
            }
        }
        log(QStringLiteral("[2/5 样本校验] 重复位姿对数=%1").arg(duplicateCount));

        double minX = validSamples.front()->robotPose.x;
        double maxX = minX;
        double minY = validSamples.front()->robotPose.y;
        double maxY = minY;
        double minZ = validSamples.front()->robotPose.z;
        double maxZ = minZ;
        int behindCameraCount = 0;

        for (const auto* sample : validSamples)
        {
            minX = std::min(minX, sample->robotPose.x);
            maxX = std::max(maxX, sample->robotPose.x);
            minY = std::min(minY, sample->robotPose.y);
            maxY = std::max(maxY, sample->robotPose.y);
            minZ = std::min(minZ, sample->robotPose.z);
            maxZ = std::max(maxZ, sample->robotPose.z);
            if (sample->markerInCamera.z <= 0.0)
            {
                ++behindCameraCount;
                log(QStringLiteral("[2/5 样本校验] 样本 %1 标定板点在相机后方: Z=%2")
                        .arg(sample->id)
                        .arg(sample->markerInCamera.z, 0, 'f', 2));
            }
        }

        const double spanX = maxX - minX;
        const double spanY = maxY - minY;
        const double spanZ = maxZ - minZ;
        log(QStringLiteral("[2/5 样本校验] 平移范围 X=%1 mm, Y=%2 mm, Z=%3 mm")
                .arg(spanX, 0, 'f', 1)
                .arg(spanY, 0, 'f', 1)
                .arg(spanZ, 0, 'f', 1));

        double minRx = validSamples.front()->robotPose.rx;
        double maxRx = minRx;
        double minRy = validSamples.front()->robotPose.ry;
        double maxRy = minRy;
        double minRz = validSamples.front()->robotPose.rz;
        double maxRz = minRz;
        for (const auto* sample : validSamples)
        {
            minRx = std::min(minRx, sample->robotPose.rx);
            maxRx = std::max(maxRx, sample->robotPose.rx);
            minRy = std::min(minRy, sample->robotPose.ry);
            maxRy = std::max(maxRy, sample->robotPose.ry);
            minRz = std::min(minRz, sample->robotPose.rz);
            maxRz = std::max(maxRz, sample->robotPose.rz);
        }
        log(QStringLiteral("[2/5 样本校验] 欧拉角分量范围 Rx=%1°, Ry=%2°, Rz=%3°")
                .arg(maxRx - minRx, 0, 'f', 3)
                .arg(maxRy - minRy, 0, 'f', 3)
                .arg(maxRz - minRz, 0, 'f', 3));

        double maxRotationDeltaDeg = 0.0;
        for (size_t i = 0; i < validSamples.size(); ++i)
        {
            const Eigen::Matrix3d rotationI = rotationFromSample(*validSamples[i], eulerType);
            for (size_t j = i + 1; j < validSamples.size(); ++j)
            {
                const Eigen::Matrix3d rotationJ = rotationFromSample(*validSamples[j], eulerType);
                const Eigen::Matrix3d delta = rotationI.transpose() * rotationJ;
                maxRotationDeltaDeg = std::max(maxRotationDeltaDeg, rotationAngleDeg(delta));
            }
        }
        log(QStringLiteral("[2/5 样本校验] 最大相对旋转=%1° (欧拉角类型: %2)")
                .arg(maxRotationDeltaDeg, 0, 'f', 1)
                .arg(robotEulerTypeDisplayName(eulerType)));

        if (duplicateCount > 0)
        {
            diagnostics.error = QStringLiteral(
                "检测到 %1 组重复机器人位姿。请删除重复样本，并增加不同位置和姿态的采集。")
                                    .arg(duplicateCount);
            log(QStringLiteral("[2/5 样本校验] 失败: %1").arg(diagnostics.error));
            return diagnostics;
        }

        if (behindCameraCount > 0)
        {
            diagnostics.error = QStringLiteral(
                "有 %1 组样本的标定板点在相机后方 (Z<=0)，请检查相机内参或角点顺序。")
                                    .arg(behindCameraCount);
            log(QStringLiteral("[2/5 样本校验] 失败: %1").arg(diagnostics.error));
            return diagnostics;
        }

        if (spanX < 1.0 && spanY < 1.0 && spanZ < 1.0)
        {
            diagnostics.error = QStringLiteral("机器人平移变化过小，请在不同空间位置采集样本。");
            log(QStringLiteral("[2/5 样本校验] 失败: %1").arg(diagnostics.error));
            return diagnostics;
        }

        if (maxRotationDeltaDeg < 5.0)
        {
            log(QStringLiteral(
                    "[2/5 样本校验] 警告: 机器人姿态变化较小 (最大相对旋转 %1°)，将继续尝试标定；"
                    "若结果异常请增加绕多轴旋转的样本，并确认欧拉角类型与机器人控制器一致。")
                    .arg(maxRotationDeltaDeg, 0, 'f', 1));
        }

        if (spanX < 5.0 || spanY < 5.0 || spanZ < 5.0)
        {
            log(QStringLiteral(
                    "[2/5 样本校验] 警告: 平移覆盖范围偏小 (X=%1 mm, Y=%2 mm, Z=%3 mm)，将继续尝试标定。")
                    .arg(spanX, 0, 'f', 1)
                    .arg(spanY, 0, 'f', 1)
                    .arg(spanZ, 0, 'f', 1));
        }

        log(QStringLiteral("[2/5 样本校验] 通过"));
        return diagnostics;
    }

    RobotTransform3d fromEigenMatrix4d(const Eigen::Matrix4d& matrix)
    {
        std::array<double, 16> values{};
        for (int row = 0; row < 4; ++row)
        {
            for (int col = 0; col < 4; ++col)
            {
                values[row * 4 + col] = matrix(row, col);
            }
        }
        return RobotTransform3d(values);
    }

    RobotTransform3d buildGripper2Base(const Pose6d& pose, RobotEulerType eulerType, bool invertRobot)
    {
        RobotTransform3d transform = fromEigenMatrix4d(toRobotPose(pose, eulerType).toTransform3D().eigen());
        if (invertRobot)
        {
            transform = transform.inverse();
        }
        return transform;
    }

    void pushOpenCvRt(const RobotTransform3d& transform, std::vector<cv::Mat>& rotations, std::vector<cv::Mat>& translations)
    {
        cv::Mat rotation(3, 3, CV_64F);
        cv::Mat translation(3, 1, CV_64F);
        const auto rotationValues = transform.rotation();
        const auto translationValues = transform.translation();
        for (int row = 0; row < 3; ++row)
        {
            for (int col = 0; col < 3; ++col)
            {
                rotation.at<double>(row, col) = rotationValues[row * 3 + col];
            }
            translation.at<double>(row, 0) = translationValues[row];
        }
        rotations.push_back(rotation);
        translations.push_back(translation);
    }

    RobotTransform3d transformFromOpenCvRt(const cv::Mat& rotation, const cv::Mat& translation)
    {
        std::array<double, 9> rotationValues{};
        std::array<double, 3> translationValues{};
        for (int row = 0; row < 3; ++row)
        {
            for (int col = 0; col < 3; ++col)
            {
                rotationValues[row * 3 + col] = rotation.at<double>(row, col);
            }
            translationValues[row] = translation.at<double>(row, 0);
        }
        return RobotTransform3d::fromRt(rotationValues, translationValues);
    }

    std::vector<double> evaluateEthSampleErrors(
        const RobotTransform3d& baseCam,
        const std::vector<RobotTransform3d>& gripper2base,
        const std::vector<RobotTransform3d>& target2cam)
    {
        const int sampleCount = static_cast<int>(gripper2base.size());
        Eigen::MatrixXd systemMatrix(3 * sampleCount, 3);
        Eigen::VectorXd systemVector(3 * sampleCount);
        std::vector<Eigen::Vector3d> measuredInBase(sampleCount);

        for (int index = 0; index < sampleCount; ++index)
        {
            const Point3d boardOrigin;
            const Point3d pointInCamera = target2cam[index].transformPoint(boardOrigin);
            const Point3d pointInBase = baseCam.transformPoint(pointInCamera);
            measuredInBase[index] = Eigen::Vector3d(pointInBase.x, pointInBase.y, pointInBase.z);

            const auto rotation = gripper2base[index].rotation();
            const auto translation = gripper2base[index].translation();
            Eigen::Matrix3d rotationMatrix;
            rotationMatrix << rotation[0], rotation[1], rotation[2],
                rotation[3], rotation[4], rotation[5],
                rotation[6], rotation[7], rotation[8];
            Eigen::Vector3d translationVector(translation[0], translation[1], translation[2]);
            systemMatrix.block<3, 3>(3 * index, 0) = rotationMatrix;
            systemVector.segment<3>(3 * index) = measuredInBase[index] - translationVector;
        }

        const Eigen::Vector3d toolPointInGripper =
            (systemMatrix.transpose() * systemMatrix).ldlt().solve(systemMatrix.transpose() * systemVector);

        std::vector<double> errors;
        errors.reserve(sampleCount);
        for (int index = 0; index < sampleCount; ++index)
        {
            const auto rotation = gripper2base[index].rotation();
            const auto translation = gripper2base[index].translation();
            Eigen::Matrix3d rotationMatrix;
            rotationMatrix << rotation[0], rotation[1], rotation[2],
                rotation[3], rotation[4], rotation[5],
                rotation[6], rotation[7], rotation[8];
            Eigen::Vector3d translationVector(translation[0], translation[1], translation[2]);
            const Eigen::Vector3d predicted = rotationMatrix * toolPointInGripper + translationVector;
            errors.push_back((predicted - measuredInBase[index]).norm());
        }
        return errors;
    }

    std::vector<double> evaluateEihSampleErrors(
        const RobotTransform3d& gripperCam,
        const std::vector<RobotTransform3d>& gripper2base,
        const std::vector<RobotTransform3d>& target2cam)
    {
        std::vector<Eigen::Vector3d> boardOriginInBase;
        boardOriginInBase.reserve(gripper2base.size());

        for (size_t index = 0; index < gripper2base.size(); ++index)
        {
            const Point3d boardOrigin;
            const Point3d pointInCamera = target2cam[index].transformPoint(boardOrigin);
            const Point3d pointInGripper = gripperCam.transformPoint(pointInCamera);
            const Point3d pointInBase = gripper2base[index].transformPoint(pointInGripper);
            boardOriginInBase.emplace_back(pointInBase.x, pointInBase.y, pointInBase.z);
        }

        Eigen::Vector3d meanPoint = Eigen::Vector3d::Zero();
        for (const auto& point : boardOriginInBase)
        {
            meanPoint += point;
        }
        meanPoint /= static_cast<double>(boardOriginInBase.size());

        std::vector<double> errors;
        errors.reserve(boardOriginInBase.size());
        for (const auto& point : boardOriginInBase)
        {
            errors.push_back((point - meanPoint).norm());
        }
        return errors;
    }

    struct OpenCvSolveAttempt
    {
        bool ok = false;
        RobotTransform3d transform;
        std::vector<double> sampleErrors;
        double meanError = 0.0;
        double maxError = 0.0;
        RobotEulerType eulerType = RobotEulerType::FixedRxRyRz;
        bool invertRobot = false;
        QString methodName;
    };

    QString openCvMethodName(cv::HandEyeCalibrationMethod method)
    {
        switch (method)
        {
        case cv::CALIB_HAND_EYE_PARK:
            return QStringLiteral("PARK");
        case cv::CALIB_HAND_EYE_HORAUD:
            return QStringLiteral("HORAUD");
        case cv::CALIB_HAND_EYE_ANDREFF:
            return QStringLiteral("ANDREFF");
        case cv::CALIB_HAND_EYE_DANIILIDIS:
            return QStringLiteral("DANIILIDIS");
        case cv::CALIB_HAND_EYE_TSAI:
        default:
            return QStringLiteral("TSAI");
        }
    }

    std::vector<RobotEulerType> buildEulerCandidates(RobotEulerType selected)
    {
        const RobotEulerType options[] = {
            selected,
            RobotEulerType::FixedRxRyRz,
            RobotEulerType::FixedRzRyRx,
            RobotEulerType::DynamicRzRyRx,
            RobotEulerType::DynamicRzRxRy,
            RobotEulerType::DynamicRxRyRz,
            RobotEulerType::FixedRzRxRy,
            RobotEulerType::DynamicRxRzRy
        };

        std::vector<RobotEulerType> candidates;
        for (RobotEulerType option : options)
        {
            if (std::find(candidates.begin(), candidates.end(), option) == candidates.end())
            {
                candidates.push_back(option);
            }
        }
        return candidates;
    }

    OpenCvSolveAttempt tryOpenCvHandEyeOnce(
        const std::vector<const RobotCalibrationSample*>& samples,
        CalibrationType type,
        RobotEulerType eulerType,
        bool invertRobot,
        cv::HandEyeCalibrationMethod method)
    {
        OpenCvSolveAttempt attempt;
        attempt.eulerType = eulerType;
        attempt.invertRobot = invertRobot;
        attempt.methodName = openCvMethodName(method);

        std::vector<cv::Mat> gripperRotations;
        std::vector<cv::Mat> gripperTranslations;
        std::vector<cv::Mat> targetRotations;
        std::vector<cv::Mat> targetTranslations;
        std::vector<RobotTransform3d> gripper2base;
        std::vector<RobotTransform3d> target2cam;
        gripperRotations.reserve(samples.size());
        gripperTranslations.reserve(samples.size());
        targetRotations.reserve(samples.size());
        targetTranslations.reserve(samples.size());
        gripper2base.reserve(samples.size());
        target2cam.reserve(samples.size());

        for (const RobotCalibrationSample* sample : samples)
        {
            const RobotTransform3d robotTransform = buildGripper2Base(sample->robotPose, eulerType, invertRobot);
            gripper2base.push_back(robotTransform);
            target2cam.push_back(sample->boardInCamera);
            pushOpenCvRt(robotTransform, gripperRotations, gripperTranslations);
            pushOpenCvRt(sample->boardInCamera, targetRotations, targetTranslations);
        }

        cv::Mat rotationCamToHand;
        cv::Mat translationCamToHand;
        try
        {
            cv::calibrateHandEye(
                gripperRotations,
                gripperTranslations,
                targetRotations,
                targetTranslations,
                rotationCamToHand,
                translationCamToHand,
                method);
        }
        catch (...)
        {
            return attempt;
        }

        if (rotationCamToHand.empty() || translationCamToHand.empty())
        {
            return attempt;
        }

        attempt.transform = transformFromOpenCvRt(rotationCamToHand, translationCamToHand);
        if (type == CalibrationType::EyeToHand)
        {
            attempt.sampleErrors = evaluateEthSampleErrors(attempt.transform, gripper2base, target2cam);
        }
        else
        {
            attempt.sampleErrors = evaluateEihSampleErrors(attempt.transform, gripper2base, target2cam);
        }

        summarizeSampleErrors(attempt.sampleErrors, attempt.meanError, attempt.maxError);
        attempt.ok = attempt.meanError >= 0.0 && std::isfinite(attempt.meanError);
        return attempt;
    }

    OpenCvSolveAttempt searchBestOpenCvHandEye(
        const std::vector<const RobotCalibrationSample*>& samples,
        CalibrationType type,
        RobotEulerType selectedEulerType,
        QStringList& logs)
    {
        const cv::HandEyeCalibrationMethod methods[] = {
            cv::CALIB_HAND_EYE_TSAI,
            cv::CALIB_HAND_EYE_PARK,
            cv::CALIB_HAND_EYE_HORAUD,
            cv::CALIB_HAND_EYE_ANDREFF,
            cv::CALIB_HAND_EYE_DANIILIDIS
        };

        OpenCvSolveAttempt bestAttempt;
        const std::vector<RobotEulerType> eulerCandidates = buildEulerCandidates(selectedEulerType);

        for (RobotEulerType eulerType : eulerCandidates)
        {
            for (bool invertRobot : {false, true})
            {
                for (cv::HandEyeCalibrationMethod method : methods)
                {
                    const OpenCvSolveAttempt attempt =
                        tryOpenCvHandEyeOnce(samples, type, eulerType, invertRobot, method);
                    if (!attempt.ok)
                    {
                        continue;
                    }

                    logs.append(QStringLiteral(
                                      "[4/5 求解器] 尝试 OpenCV/%1, 欧拉角=%2, 位姿逆=%3 -> 平均残差 %4 mm")
                                      .arg(attempt.methodName)
                                      .arg(robotEulerTypeDisplayName(eulerType))
                                      .arg(invertRobot ? QStringLiteral("是") : QStringLiteral("否"))
                                      .arg(attempt.meanError, 0, 'f', 2));

                    if (!bestAttempt.ok || attempt.meanError < bestAttempt.meanError)
                    {
                        bestAttempt = attempt;
                    }
                }
            }
        }

        if (bestAttempt.ok)
        {
            logs.append(QStringLiteral(
                            "[4/5 求解器] 最优组合: OpenCV/%1, 欧拉角=%2, 位姿逆=%3, 平均残差=%4 mm, 最大残差=%5 mm")
                            .arg(bestAttempt.methodName)
                            .arg(robotEulerTypeDisplayName(bestAttempt.eulerType))
                            .arg(bestAttempt.invertRobot ? QStringLiteral("是") : QStringLiteral("否"))
                            .arg(bestAttempt.meanError, 0, 'f', 2)
                            .arg(bestAttempt.maxError, 0, 'f', 2));
        }

        return bestAttempt;
    }

    RobotHandEyeEngine::DetectResult runChessboardDetect(const cv::Mat& image, const BoardParams& board)
    {
        RobotHandEyeEngine::DetectResult result;
        if (image.empty())
        {
            result.message = QStringLiteral("无法读取图像。");
            return result;
        }

        const handeye::RobotCalibBoardConfig config = buildBoardConfig(board);
        std::vector<cv::Point2f> pixelCorners;
        std::vector<cv::Point3f> worldCorners;
        cv::Mat annotated;
        const int detectCode = handeye::RobotChessboardDetector::detect(
            image, annotated, pixelCorners, worldCorners, config, 1);

        if (detectCode != 1)
        {
            result.message = QStringLiteral(
                "未检测到完整棋盘格。请确认方格列数=%1、行数=%2，"
                "并检查图像清晰度与光照。")
                                 .arg(board.cols)
                                 .arg(board.rows);
            return result;
        }

        result.corners.reserve(pixelCorners.size());
        for (const auto& point : pixelCorners)
        {
            result.corners.push_back({point.x, point.y});
        }

        result.annotatedImage = matToQImage(annotated);
        result.success = true;
        result.message = QStringLiteral("OpenCV 检测到 %1 个角点。").arg(result.corners.size());
        return result;
    }
}

RobotHandEyeEngine::DetectResult RobotHandEyeEngine::detectChessboard(
    const QString& imagePath,
    const BoardParams& board) const
{
    return runChessboardDetect(loadImageMat(imagePath), board);
}

RobotHandEyeEngine::DetectResult RobotHandEyeEngine::detectChessboard(
    const QImage& image,
    const BoardParams& board) const
{
    return runChessboardDetect(loadImageMat(image), board);
}

bool RobotHandEyeEngine::estimateMarkerPoint(
    const std::vector<Point2d>& corners,
    const BoardParams& board,
    const RobotCameraIntrinsics& intrinsics,
    Point3d& markerInCamera,
    RobotTransform3d& boardInCamera,
    double& reprojectionError,
    QString& message) const
{
    const int expected = board.innerCornerCount();
    if (static_cast<int>(corners.size()) != expected)
    {
        message = QStringLiteral("角点数量与标定板参数不匹配。");
        return false;
    }

    std::vector<cv::Point2f> pixelCorners;
    pixelCorners.reserve(corners.size());
    for (const auto& corner : corners)
    {
        pixelCorners.emplace_back(static_cast<float>(corner.x), static_cast<float>(corner.y));
    }

    std::vector<cv::Point3f> worldCorners;
    worldCorners.reserve(expected);
    for (int row = 0; row < board.innerCornerRows(); ++row)
    {
        for (int col = 0; col < board.innerCornerCols(); ++col)
        {
            worldCorners.emplace_back(
                static_cast<float>(col * board.squareSizeMm),
                static_cast<float>(row * board.squareSizeMm),
                0.0f);
        }
    }

    const cv::Mat cameraMatrix = buildCameraMatrix(intrinsics);
    const cv::Mat distortion = buildDistortion(intrinsics);
    cv::Mat rotationVector;
    cv::Mat translationVector;
    const bool solved = cv::solvePnP(
        worldCorners,
        pixelCorners,
        cameraMatrix,
        distortion,
        rotationVector,
        translationVector);

    if (!solved)
    {
        message = QStringLiteral("solvePnP 解算失败。");
        return false;
    }

    markerInCamera = {
        translationVector.at<double>(0),
        translationVector.at<double>(1),
        translationVector.at<double>(2)
    };

    cv::Mat rotationMatrix;
    cv::Rodrigues(rotationVector, rotationMatrix);
    std::array<double, 9> rotationValues{};
    for (int row = 0; row < 3; ++row)
    {
        for (int col = 0; col < 3; ++col)
        {
            rotationValues[row * 3 + col] = rotationMatrix.at<double>(row, col);
        }
    }
    boardInCamera = RobotTransform3d::fromRt(
        rotationValues,
        {markerInCamera.x, markerInCamera.y, markerInCamera.z});

    std::vector<cv::Point2f> projected;
    cv::projectPoints(
        worldCorners,
        rotationVector,
        translationVector,
        cameraMatrix,
        distortion,
        projected);

    double totalError = 0.0;
    for (size_t i = 0; i < projected.size(); ++i)
    {
        const double dx = projected[i].x - pixelCorners[i].x;
        const double dy = projected[i].y - pixelCorners[i].y;
        totalError += std::sqrt(dx * dx + dy * dy);
    }
    reprojectionError = totalError / static_cast<double>(projected.size());

    message = QStringLiteral("PnP 成功，重投影误差 %1 px").arg(reprojectionError, 0, 'f', 3);
    return true;
}

RobotHandEyeEngine::CalibrateResult RobotHandEyeEngine::calibrate(
    CalibrationType type,
    RobotEulerType robotEulerType,
    const std::vector<RobotCalibrationSample>& samples) const
{
    CalibrateResult result;
    appendCalibrateLog(result, QStringLiteral("========== 手眼标定引擎 =========="));
    appendCalibrateLog(
        result,
        QStringLiteral("[1/5 输入] 标定类型=%1, 欧拉角=%2, 样本总数=%3")
            .arg(calibrationTypeToString(type))
            .arg(robotEulerTypeDisplayName(robotEulerType))
            .arg(samples.size()));

    if (samples.size() < 5)
    {
        result.message = QStringLiteral("手眼算法至少需要 5 组有效样本。");
        appendCalibrateLog(result, QStringLiteral("[1/5 输入] 失败: %1").arg(result.message));
        return result;
    }

    const SampleValidationResult validation = analyzeCalibrationSamples(samples, robotEulerType);
    result.logLines.append(validation.logs);
    if (!validation.error.isEmpty())
    {
        result.message = validation.error;
        return result;
    }

    std::vector<const RobotCalibrationSample*> validSamples;
    validSamples.reserve(samples.size());

    appendCalibrateLog(result, QStringLiteral("[3/5 数据组装] 开始写入 board/robot 位姿对"));
    for (const auto& sample : samples)
    {
        if (!sample.cornersValid || !sample.poseValid)
        {
            continue;
        }

        validSamples.push_back(&sample);

        const QString imageName = QFileInfo(sample.imagePath).fileName();
        appendCalibrateLog(
            result,
            QStringLiteral("[3/5 数据组装] 样本 %1 (%2): marker=(%3,%4,%5) mm, reproj=%6 px, pose=(%7,%8,%9 / %10,%11,%12)")
                .arg(sample.id)
                .arg(imageName)
                .arg(sample.markerInCamera.x, 0, 'f', 2)
                .arg(sample.markerInCamera.y, 0, 'f', 2)
                .arg(sample.markerInCamera.z, 0, 'f', 2)
                .arg(sample.reprojectionError, 0, 'f', 3)
                .arg(sample.robotPose.x, 0, 'f', 2)
                .arg(sample.robotPose.y, 0, 'f', 2)
                .arg(sample.robotPose.z, 0, 'f', 2)
                .arg(sample.robotPose.rx, 0, 'f', 3)
                .arg(sample.robotPose.ry, 0, 'f', 3)
                .arg(sample.robotPose.rz, 0, 'f', 3));
    }

    if (validSamples.size() < 5)
    {
        result.message = QStringLiteral("有效样本不足 5 组，无法执行手眼标定。");
        appendCalibrateLog(result, QStringLiteral("[3/5 数据组装] 失败: %1").arg(result.message));
        return result;
    }
    appendCalibrateLog(
        result,
        QStringLiteral("[3/5 数据组装] 完成，有效位姿对=%1").arg(validSamples.size()));

    appendCalibrateLog(
        result,
        QStringLiteral("[4/5 求解器] 模式=%1, OpenCV calibrateHandEye + 多算法/欧拉角自动搜索")
            .arg(type == CalibrationType::EyeInHand ? QStringLiteral("眼在手上") : QStringLiteral("眼在手外")));

    const OpenCvSolveAttempt bestAttempt =
        searchBestOpenCvHandEye(validSamples, type, robotEulerType, result.logLines);

    if (!bestAttempt.ok)
    {
        result.message = QStringLiteral(
            "手眼标定求解失败。常见原因：\n"
            "1. 机器人欧拉角类型与控制器不一致（可尝试“固定欧拉角 RX RY RZ”）；\n"
            "2. 样本位姿重复或运动范围不足；\n"
            "3. 眼在手外模式下位姿应为机器人基坐标系到末端法兰的变换。");
        appendCalibrateLog(result, QStringLiteral("[4/5 求解器] 失败: 未找到有效解"));
        appendCalibrateLog(result, QStringLiteral("[5/5 结果] 标定未成功"));
        return result;
    }

    result.transform = bestAttempt.transform;
    result.sampleErrors = bestAttempt.sampleErrors;
    result.meanSampleErrorMm = bestAttempt.meanError;
    result.maxSampleErrorMm = bestAttempt.maxError;
    result.translationErrorMm = result.meanSampleErrorMm;

    if (bestAttempt.eulerType != robotEulerType)
    {
        appendCalibrateLog(
            result,
            QStringLiteral("[4/5 求解器] 提示: 自动匹配欧拉角=%1（与当前设置 %2 不同，建议在设置中确认）")
                .arg(robotEulerTypeDisplayName(bestAttempt.eulerType))
                .arg(robotEulerTypeDisplayName(robotEulerType)));
    }
    if (bestAttempt.invertRobot)
    {
        appendCalibrateLog(
            result,
            QStringLiteral("[4/5 求解器] 提示: 使用了机器人位姿逆变换，请确认导入的位姿是基坐标系→法兰。"));
    }

    constexpr double kMaxAcceptableMeanErrorMm = 50.0;
    if (result.meanSampleErrorMm > kMaxAcceptableMeanErrorMm)
    {
        result.message = QStringLiteral(
            "%1 标定结果质量不足：平均残差 %2 mm，最大残差 %3 mm。"
            "请检查机器人欧拉角类型、位姿坐标系(眼在手外应为基坐标系到法兰)及样本运动范围。")
                         .arg(calibrationTypeToString(type))
                         .arg(result.meanSampleErrorMm, 0, 'f', 2)
                         .arg(result.maxSampleErrorMm, 0, 'f', 2);
        appendCalibrateLog(result, QStringLiteral("[5/5 结果] 失败: %1").arg(result.message));
        return result;
    }

    result.success = true;
    result.message = QStringLiteral("%1 标定成功，平均残差 = %2 mm，最大残差 = %3 mm")
                         .arg(calibrationTypeToString(type))
                         .arg(result.meanSampleErrorMm, 0, 'f', 4)
                         .arg(result.maxSampleErrorMm, 0, 'f', 4);

    appendCalibrateLog(
        result,
        QStringLiteral("[4/5 求解器] 成功, 算法=%1, 平均残差=%2 mm, 最大残差=%3 mm")
            .arg(bestAttempt.methodName)
            .arg(result.meanSampleErrorMm, 0, 'f', 4)
            .arg(result.maxSampleErrorMm, 0, 'f', 4));
    appendCalibrateLog(result, QStringLiteral("[5/5 结果] 标定成功"));
    for (size_t i = 0; i < result.sampleErrors.size(); ++i)
    {
        appendCalibrateLog(
            result,
            QStringLiteral("[5/5 结果] 样本 %1 残差=%2 mm").arg(i + 1).arg(result.sampleErrors[i], 0, 'f', 4));
    }
    return result;
}
