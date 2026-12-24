#include "calibration/RobotDepthColorAligner.h"

#include "handeye/RobotChessboardDetector.h"
#include "handeye/RobotHandEyeTypes.h"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>

namespace
{
constexpr double kParallelAngleDeg = 8.0;
constexpr int kMinPlanePoints = 40;
constexpr int kRansacIterations = 120;

cv::Point3d undistortPixel(
    double u,
    double v,
    double zMm,
    const RobotCameraIntrinsics& intrinsics)
{
    std::vector<cv::Point2d> src{{u, v}};
    std::vector<cv::Point2d> dst;
    cv::undistortPoints(
        src,
        dst,
        RobotDepthColorAligner::cameraMatrix(intrinsics),
        RobotDepthColorAligner::distortionCoeffs(intrinsics));
    return {dst.front().x * zMm, dst.front().y * zMm, zMm};
}

void orientPlaneTowardCamera(RobotDepthColorPlane& plane, const cv::Point3d& pointOnPlane)
{
    const double norm = std::sqrt(plane.nx * plane.nx + plane.ny * plane.ny + plane.nz * plane.nz);
    if (norm < 1e-12)
    {
        plane.valid = false;
        return;
    }
    plane.nx /= norm;
    plane.ny /= norm;
    plane.nz /= norm;
    plane.d = plane.nx * pointOnPlane.x + plane.ny * pointOnPlane.y + plane.nz * pointOnPlane.z;
    if (plane.nz > 0.0)
    {
        plane.nx = -plane.nx;
        plane.ny = -plane.ny;
        plane.nz = -plane.nz;
        plane.d = -plane.d;
    }
    plane.valid = true;
}

bool fitPlaneSvd(const std::vector<cv::Point3d>& points, RobotDepthColorPlane& plane)
{
    if (points.size() < 3)
    {
        return false;
    }
    Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
    for (const cv::Point3d& point : points)
    {
        centroid += Eigen::Vector3d(point.x, point.y, point.z);
    }
    centroid /= static_cast<double>(points.size());

    Eigen::Matrix3d scatter = Eigen::Matrix3d::Zero();
    for (const cv::Point3d& point : points)
    {
        const Eigen::Vector3d delta(point.x - centroid.x(), point.y - centroid.y(), point.z - centroid.z());
        scatter += delta * delta.transpose();
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(scatter);
    if (solver.info() != Eigen::Success)
    {
        return false;
    }
    const Eigen::Vector3d normal = solver.eigenvectors().col(0);
    plane.nx = normal.x();
    plane.ny = normal.y();
    plane.nz = normal.z();
    orientPlaneTowardCamera(plane, {centroid.x(), centroid.y(), centroid.z()});
    return plane.valid;
}

double pointPlaneDistance(const RobotDepthColorPlane& plane, const cv::Point3d& point)
{
    return plane.nx * point.x + plane.ny * point.y + plane.nz * point.z - plane.d;
}

cv::Matx33d rodrigues(const cv::Vec3d& rvec)
{
    cv::Mat rotation;
    cv::Rodrigues(rvec, rotation);
    cv::Matx33d result;
    for (int r = 0; r < 3; ++r)
    {
        for (int c = 0; c < 3; ++c)
        {
            result(r, c) = rotation.at<double>(r, c);
        }
    }
    return result;
}

cv::Matx33d orthonormalize(const cv::Matx33d& rotation)
{
    Eigen::Matrix3d matrix;
    for (int r = 0; r < 3; ++r)
    {
        for (int c = 0; c < 3; ++c)
        {
            matrix(r, c) = rotation(r, c);
        }
    }
    Eigen::JacobiSVD<Eigen::Matrix3d> svd(matrix, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix3d fixed = svd.matrixU() * svd.matrixV().transpose();
    if (fixed.determinant() < 0.0)
    {
        Eigen::Matrix3d adjust = Eigen::Matrix3d::Identity();
        adjust(2, 2) = -1.0;
        fixed = svd.matrixU() * adjust * svd.matrixV().transpose();
    }
    cv::Matx33d result;
    for (int r = 0; r < 3; ++r)
    {
        for (int c = 0; c < 3; ++c)
        {
            result(r, c) = fixed(r, c);
        }
    }
    return result;
}

double maxNormalAngleDeg(const std::vector<RobotDepthColorPoseObservation>& observations)
{
    double maxAngle = 0.0;
    for (size_t i = 0; i < observations.size(); ++i)
    {
        const auto& a = observations[i].colorPlane;
        for (size_t j = i + 1; j < observations.size(); ++j)
        {
            const auto& b = observations[j].colorPlane;
            const double dot = std::clamp(a.nx * b.nx + a.ny * b.ny + a.nz * b.nz, -1.0, 1.0);
            maxAngle = std::max(maxAngle, std::acos(dot) * 180.0 / CV_PI);
        }
    }
    return maxAngle;
}

double residualRms(
    const std::vector<RobotDepthColorPoseObservation>& observations,
    const cv::Matx33d& rotation,
    const cv::Vec3d& translation)
{
    double sumSq = 0.0;
    int count = 0;
    for (const RobotDepthColorPoseObservation& observation : observations)
    {
        for (const cv::Point3d& point : observation.depthPointsMm)
        {
            const cv::Vec3d transformed = rotation * cv::Vec3d(point.x, point.y, point.z) + translation;
            const double residual =
                observation.colorPlane.nx * transformed[0]
                + observation.colorPlane.ny * transformed[1]
                + observation.colorPlane.nz * transformed[2]
                - observation.colorPlane.d;
            sumSq += residual * residual;
            ++count;
        }
    }
    if (count == 0)
    {
        return std::numeric_limits<double>::infinity();
    }
    return std::sqrt(sumSq / static_cast<double>(count));
}
}

cv::Mat RobotDepthColorAligner::cameraMatrix(const RobotCameraIntrinsics& intrinsics)
{
    return (cv::Mat_<double>(3, 3) <<
        intrinsics.fx, 0.0, intrinsics.cx,
        0.0, intrinsics.fy, intrinsics.cy,
        0.0, 0.0, 1.0);
}

cv::Mat RobotDepthColorAligner::distortionCoeffs(const RobotCameraIntrinsics& intrinsics)
{
    return (cv::Mat_<double>(1, 5) << intrinsics.k1, intrinsics.k2, intrinsics.p1, intrinsics.p2, 0.0);
}

bool RobotDepthColorAligner::detectBoardCorners(
    const cv::Mat& bgrImage,
    const BoardParams& board,
    std::vector<cv::Point2f>& corners,
    cv::Mat& annotatedBgr,
    QString& message)
{
    corners.clear();
    annotatedBgr.release();
    message.clear();
    if (bgrImage.empty())
    {
        message = QStringLiteral("彩色图为空，无法检测标定板。");
        return false;
    }
    if (board.innerCornerCols() < 2 || board.innerCornerRows() < 2)
    {
        message = QStringLiteral("标定板行列不足，无法检测内角点。");
        return false;
    }

    handeye::RobotCalibBoardConfig config;
    config.pattern = handeye::CalibPattern::Chessboard;
    config.cols = board.innerCornerCols();
    config.rows = board.innerCornerRows();
    config.squareSizeMm = board.squareSizeMm;

    std::vector<cv::Point3f> worldCorners;
    const int found = handeye::RobotChessboardDetector::detect(
        bgrImage,
        annotatedBgr,
        corners,
        worldCorners,
        config,
        1);
    if (found <= 0 || static_cast<int>(corners.size()) != board.innerCornerCount())
    {
        message = QStringLiteral("未检出完整棋盘格角点。");
        if (annotatedBgr.empty())
        {
            annotatedBgr = bgrImage.clone();
        }
        return false;
    }

    message = QStringLiteral("已检出 %1 个角点。").arg(static_cast<int>(corners.size()));
    return true;
}

bool RobotDepthColorAligner::estimateColorPlane(
    const std::vector<cv::Point2f>& corners,
    const BoardParams& board,
    const RobotCameraIntrinsics& colorIntrinsics,
    RobotDepthColorPlane& plane,
    double& reprojectionErrorPx,
    QString& message)
{
    plane = {};
    reprojectionErrorPx = 0.0;
    message.clear();
    if (static_cast<int>(corners.size()) != board.innerCornerCount())
    {
        message = QStringLiteral("角点数量与标定板参数不匹配。");
        return false;
    }

    std::vector<cv::Point3f> objectPoints;
    objectPoints.reserve(corners.size());
    for (int row = 0; row < board.innerCornerRows(); ++row)
    {
        for (int col = 0; col < board.innerCornerCols(); ++col)
        {
            objectPoints.emplace_back(
                static_cast<float>(col * board.squareSizeMm),
                static_cast<float>(row * board.squareSizeMm),
                0.0f);
        }
    }

    cv::Mat rvec;
    cv::Mat tvec;
    if (!cv::solvePnP(
            objectPoints,
            corners,
            cameraMatrix(colorIntrinsics),
            distortionCoeffs(colorIntrinsics),
            rvec,
            tvec,
            false,
            cv::SOLVEPNP_ITERATIVE))
    {
        message = QStringLiteral("彩色板面位姿求解失败。");
        return false;
    }

    std::vector<cv::Point2f> projected;
    cv::projectPoints(
        objectPoints,
        rvec,
        tvec,
        cameraMatrix(colorIntrinsics),
        distortionCoeffs(colorIntrinsics),
        projected);
    double errorSum = 0.0;
    for (size_t i = 0; i < corners.size(); ++i)
    {
        errorSum += cv::norm(projected[i] - corners[i]);
    }
    reprojectionErrorPx = errorSum / static_cast<double>(corners.size());

    cv::Mat rotation;
    cv::Rodrigues(rvec, rotation);
    const cv::Point3d origin(
        tvec.at<double>(0),
        tvec.at<double>(1),
        tvec.at<double>(2));
    plane.nx = rotation.at<double>(0, 2);
    plane.ny = rotation.at<double>(1, 2);
    plane.nz = rotation.at<double>(2, 2);
    orientPlaneTowardCamera(plane, origin);
    if (!plane.valid)
    {
        message = QStringLiteral("彩色板面法向无效。");
        return false;
    }

    message = QStringLiteral("彩色板面已求出，重投影误差 %1 px。").arg(reprojectionErrorPx, 0, 'f', 3);
    return true;
}

bool RobotDepthColorAligner::depthImageToMillimeters(
    const cv::Mat& depthImage,
    double depthMmScale,
    cv::Mat& depthMm,
    QString& message)
{
    depthMm.release();
    message.clear();
    if (depthImage.empty() || depthImage.channels() != 1)
    {
        message = QStringLiteral("深度图不是单通道毫米深度。");
        return false;
    }

    if (depthImage.type() == CV_32FC1)
    {
        depthImage.copyTo(depthMm);
        std::vector<float> positive;
        positive.reserve(256);
        for (int row = 0; row < depthMm.rows && positive.size() < 256; row += 8)
        {
            const float* line = depthMm.ptr<float>(row);
            for (int col = 0; col < depthMm.cols && positive.size() < 256; col += 8)
            {
                if (std::isfinite(line[col]) && line[col] > 0.0f)
                {
                    positive.push_back(line[col]);
                }
            }
        }
        if (positive.empty())
        {
            message = QStringLiteral("深度图没有有效深度。");
            return false;
        }
        std::nth_element(positive.begin(), positive.begin() + positive.size() / 2, positive.end());
        const float median = positive[positive.size() / 2];
        if (median < 20.0f)
        {
            depthMm *= 1000.0;
            message = QStringLiteral("浮点深度中位数小于 20，已按米换算为毫米。");
        }
        else
        {
            message = QStringLiteral("浮点深度按毫米使用。");
        }
        return true;
    }

    if (depthImage.type() != CV_16UC1 && depthImage.type() != CV_8UC1)
    {
        message = QStringLiteral("不支持的深度图类型。");
        return false;
    }
    if (!(depthMmScale > 0.0))
    {
        message = QStringLiteral("深度毫米比例必须大于 0。");
        return false;
    }

    depthMm = cv::Mat(depthImage.size(), CV_32FC1);
    for (int row = 0; row < depthImage.rows; ++row)
    {
        float* out = depthMm.ptr<float>(row);
        for (int col = 0; col < depthImage.cols; ++col)
        {
            const double raw = depthImage.type() == CV_16UC1
                ? static_cast<double>(depthImage.at<uint16_t>(row, col))
                : static_cast<double>(depthImage.at<uint8_t>(row, col));
            out[col] = raw > 0.0 ? static_cast<float>(raw * depthMmScale) : 0.0f;
        }
    }
    message = QStringLiteral("整数深度已按毫米比例 %1 换算。").arg(depthMmScale, 0, 'g', 6);
    return true;
}

bool RobotDepthColorAligner::fitDepthPlane(
    const cv::Mat& depthMm,
    const std::vector<cv::Point2f>& polygon,
    const RobotCameraIntrinsics& depthIntrinsics,
    RobotDepthColorPlane& plane,
    std::vector<cv::Point3d>& inlierPointsMm,
    QString& message)
{
    plane = {};
    inlierPointsMm.clear();
    message.clear();
    if (depthMm.empty() || depthMm.type() != CV_32FC1)
    {
        message = QStringLiteral("深度图尚未换成毫米浮点图。");
        return false;
    }
    if (polygon.size() < 3)
    {
        message = QStringLiteral("请先在深度图上圈出板面内部。");
        return false;
    }

    std::vector<cv::Point3d> points;
    std::vector<float> depths;
    for (int row = 0; row < depthMm.rows; ++row)
    {
        const float* line = depthMm.ptr<float>(row);
        for (int col = 0; col < depthMm.cols; ++col)
        {
            const float z = line[col];
            if (!std::isfinite(z) || z <= 0.0f)
            {
                continue;
            }
            if (cv::pointPolygonTest(polygon, cv::Point2f(static_cast<float>(col), static_cast<float>(row)), false) < 0.0)
            {
                continue;
            }
            points.push_back(undistortPixel(col, row, z, depthIntrinsics));
            depths.push_back(z);
        }
    }
    if (static_cast<int>(points.size()) < kMinPlanePoints)
    {
        message = QStringLiteral("圈内有效深度太少（%1），无法拟合板面。").arg(static_cast<int>(points.size()));
        return false;
    }

    std::nth_element(depths.begin(), depths.begin() + depths.size() / 2, depths.end());
    const double inlierThresholdMm = std::max(2.0, 0.004 * static_cast<double>(depths[depths.size() / 2]));

    std::mt19937 rng(20261223);
    std::uniform_int_distribution<int> pick(0, static_cast<int>(points.size()) - 1);
    int bestCount = 0;
    RobotDepthColorPlane bestPlane;
    for (int iter = 0; iter < kRansacIterations; ++iter)
    {
        const cv::Point3d& a = points[static_cast<size_t>(pick(rng))];
        const cv::Point3d& b = points[static_cast<size_t>(pick(rng))];
        const cv::Point3d& c = points[static_cast<size_t>(pick(rng))];
        const cv::Point3d ab = b - a;
        const cv::Point3d ac = c - a;
        cv::Point3d normal = ab.cross(ac);
        const double norm = std::sqrt(normal.dot(normal));
        if (norm < 1e-9)
        {
            continue;
        }
        RobotDepthColorPlane candidate;
        candidate.nx = normal.x / norm;
        candidate.ny = normal.y / norm;
        candidate.nz = normal.z / norm;
        orientPlaneTowardCamera(candidate, a);
        int count = 0;
        for (const cv::Point3d& point : points)
        {
            if (std::abs(pointPlaneDistance(candidate, point)) <= inlierThresholdMm)
            {
                ++count;
            }
        }
        if (count > bestCount)
        {
            bestCount = count;
            bestPlane = candidate;
        }
    }

    if (bestCount < kMinPlanePoints)
    {
        message = QStringLiteral("板面内点不足，深度平面拟合失败。");
        return false;
    }

    std::vector<cv::Point3d> inliers;
    inliers.reserve(static_cast<size_t>(bestCount));
    for (const cv::Point3d& point : points)
    {
        if (std::abs(pointPlaneDistance(bestPlane, point)) <= inlierThresholdMm)
        {
            inliers.push_back(point);
        }
    }
    if (!fitPlaneSvd(inliers, plane))
    {
        message = QStringLiteral("深度平面精化失败。");
        return false;
    }

    inlierPointsMm.clear();
    for (const cv::Point3d& point : inliers)
    {
        if (std::abs(pointPlaneDistance(plane, point)) <= inlierThresholdMm)
        {
            inlierPointsMm.push_back(point);
        }
    }
    if (static_cast<int>(inlierPointsMm.size()) < kMinPlanePoints)
    {
        message = QStringLiteral("精化后板面内点不足。");
        plane = {};
        inlierPointsMm.clear();
        return false;
    }

    message = QStringLiteral("深度板面已拟合，内点 %1。").arg(static_cast<int>(inlierPointsMm.size()));
    return true;
}

bool RobotDepthColorAligner::solveExtrinsics(
    const std::vector<RobotDepthColorPoseObservation>& observations,
    RobotDepthColorExtrinsics& extrinsics,
    QString& message)
{
    extrinsics = {};
    message.clear();
    if (observations.size() < 2)
    {
        message = QStringLiteral("至少需要两组已拟合板面的姿态才能求旋转。");
        return false;
    }

    const double maxAngle = maxNormalAngleDeg(observations);
    if (maxAngle < kParallelAngleDeg)
    {
        message = QStringLiteral("板面法向接近平行（最大夹角 %1°），无法可靠求解外参。")
            .arg(maxAngle, 0, 'f', 2);
        return false;
    }

    Eigen::Matrix3d correlation = Eigen::Matrix3d::Zero();
    for (const RobotDepthColorPoseObservation& observation : observations)
    {
        const Eigen::Vector3d colorNormal(
            observation.colorPlane.nx, observation.colorPlane.ny, observation.colorPlane.nz);
        const Eigen::Vector3d depthNormal(
            observation.depthPlane.nx, observation.depthPlane.ny, observation.depthPlane.nz);
        correlation += depthNormal * colorNormal.transpose();
    }
    Eigen::JacobiSVD<Eigen::Matrix3d> svd(correlation, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix3d rotationEigen = svd.matrixV() * svd.matrixU().transpose();
    if (rotationEigen.determinant() < 0.0)
    {
        Eigen::Matrix3d adjust = Eigen::Matrix3d::Identity();
        adjust(2, 2) = -1.0;
        rotationEigen = svd.matrixV() * adjust * svd.matrixU().transpose();
    }

    cv::Matx33d rotation;
    for (int r = 0; r < 3; ++r)
    {
        for (int c = 0; c < 3; ++c)
        {
            rotation(r, c) = rotationEigen(r, c);
        }
    }

    if (observations.size() < 3)
    {
        message = QStringLiteral("平移至少需要三组互不平行的板面。");
        return false;
    }

    Eigen::Matrix3d normalScatter = Eigen::Matrix3d::Zero();
    Eigen::Vector3d rhs = Eigen::Vector3d::Zero();
    for (const RobotDepthColorPoseObservation& observation : observations)
    {
        const Eigen::Vector3d normal(
            observation.colorPlane.nx, observation.colorPlane.ny, observation.colorPlane.nz);
        normalScatter += normal * normal.transpose();
        rhs += normal * (observation.colorPlane.d - observation.depthPlane.d);
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> rankSolver(normalScatter);
    if (rankSolver.info() != Eigen::Success || rankSolver.eigenvalues()(0) < 1e-4)
    {
        message = QStringLiteral("板面朝向不足以约束平移的三个分量。");
        return false;
    }
    const Eigen::Vector3d translationEigen = normalScatter.ldlt().solve(rhs);
    cv::Vec3d translation(translationEigen.x(), translationEigen.y(), translationEigen.z());

    cv::Mat rotationMat(3, 3, CV_64F);
    for (int r = 0; r < 3; ++r)
    {
        for (int c = 0; c < 3; ++c)
        {
            rotationMat.at<double>(r, c) = rotation(r, c);
        }
    }
    cv::Mat rvec;
    cv::Rodrigues(rotationMat, rvec);
    cv::Vec3d omega(rvec.at<double>(0), rvec.at<double>(1), rvec.at<double>(2));

    double previousRms = residualRms(observations, rotation, translation);
    for (int iter = 0; iter < 25; ++iter)
    {
        Eigen::Matrix<double, 6, 6> hessian = Eigen::Matrix<double, 6, 6>::Zero();
        Eigen::Matrix<double, 6, 1> gradient = Eigen::Matrix<double, 6, 1>::Zero();
        rotation = rodrigues(omega);
        for (const RobotDepthColorPoseObservation& observation : observations)
        {
            const Eigen::Vector3d normal(
                observation.colorPlane.nx, observation.colorPlane.ny, observation.colorPlane.nz);
            for (const cv::Point3d& point : observation.depthPointsMm)
            {
                const cv::Vec3d rotated = rotation * cv::Vec3d(point.x, point.y, point.z);
                const cv::Vec3d transformed = rotated + translation;
                const double residual =
                    observation.colorPlane.nx * transformed[0]
                    + observation.colorPlane.ny * transformed[1]
                    + observation.colorPlane.nz * transformed[2]
                    - observation.colorPlane.d;
                const Eigen::Vector3d rotatedPoint(rotated[0], rotated[1], rotated[2]);
                Eigen::Matrix<double, 6, 1> jacobian;
                jacobian.head<3>() = rotatedPoint.cross(normal);
                jacobian.tail<3>() = normal;
                hessian += jacobian * jacobian.transpose();
                gradient += jacobian * residual;
            }
        }
        const Eigen::Matrix<double, 6, 1> delta = hessian.ldlt().solve(-gradient);
        if (!delta.allFinite())
        {
            break;
        }
        omega += cv::Vec3d(delta[0], delta[1], delta[2]);
        translation += cv::Vec3d(delta[3], delta[4], delta[5]);
        rotation = orthonormalize(rodrigues(omega));
        cv::Mat refined(3, 3, CV_64F);
        for (int r = 0; r < 3; ++r)
        {
            for (int c = 0; c < 3; ++c)
            {
                refined.at<double>(r, c) = rotation(r, c);
            }
        }
        cv::Rodrigues(refined, rvec);
        omega = cv::Vec3d(rvec.at<double>(0), rvec.at<double>(1), rvec.at<double>(2));
        const double rms = residualRms(observations, rotation, translation);
        if (std::abs(previousRms - rms) < 1e-6)
        {
            previousRms = rms;
            break;
        }
        previousRms = rms;
    }

    extrinsics.rotation = rotation;
    extrinsics.translationMm = translation;
    extrinsics.rmsMm = previousRms;
    extrinsics.valid = std::isfinite(previousRms);
    if (!extrinsics.valid)
    {
        message = QStringLiteral("外参精化失败。");
        return false;
    }
    message = QStringLiteral("外参已求出，点到平面 RMS %1 mm。").arg(previousRms, 0, 'f', 3);
    return true;
}

bool RobotDepthColorAligner::alignDepthToColor(
    const cv::Mat& depthMm,
    const RobotCameraIntrinsics& depthIntrinsics,
    const RobotCameraIntrinsics& colorIntrinsics,
    const RobotDepthColorExtrinsics& extrinsics,
    const cv::Size& colorSize,
    cv::Mat& alignedDepthMm,
    QString& message)
{
    alignedDepthMm.release();
    message.clear();
    if (!extrinsics.valid)
    {
        message = QStringLiteral("尚未求出彩色与深度外参。");
        return false;
    }
    if (depthMm.empty() || depthMm.type() != CV_32FC1)
    {
        message = QStringLiteral("深度图尚未换成毫米浮点图。");
        return false;
    }
    if (colorSize.width <= 0 || colorSize.height <= 0)
    {
        message = QStringLiteral("纹理图尺寸无效。");
        return false;
    }

    alignedDepthMm = cv::Mat(colorSize, CV_32FC1, cv::Scalar(0));
    int written = 0;
    for (int row = 0; row < depthMm.rows; ++row)
    {
        const float* line = depthMm.ptr<float>(row);
        for (int col = 0; col < depthMm.cols; ++col)
        {
            const float z = line[col];
            if (!std::isfinite(z) || z <= 0.0f)
            {
                continue;
            }
            const cv::Point3d pointD = undistortPixel(col, row, z, depthIntrinsics);
            const cv::Vec3d pointC =
                extrinsics.rotation * cv::Vec3d(pointD.x, pointD.y, pointD.z) + extrinsics.translationMm;
            if (pointC[2] <= 0.0)
            {
                continue;
            }
            std::vector<cv::Point3d> objectPoints{{pointC[0], pointC[1], pointC[2]}};
            std::vector<cv::Point2d> imagePoints;
            cv::projectPoints(
                objectPoints,
                cv::Vec3d(0.0, 0.0, 0.0),
                cv::Vec3d(0.0, 0.0, 0.0),
                cameraMatrix(colorIntrinsics),
                distortionCoeffs(colorIntrinsics),
                imagePoints);
            const int u = static_cast<int>(std::lround(imagePoints.front().x));
            const int v = static_cast<int>(std::lround(imagePoints.front().y));
            if (u < 0 || v < 0 || u >= colorSize.width || v >= colorSize.height)
            {
                continue;
            }
            float& cell = alignedDepthMm.at<float>(v, u);
            const float zColor = static_cast<float>(pointC[2]);
            if (cell <= 0.0f || zColor < cell)
            {
                cell = zColor;
                ++written;
            }
        }
    }

    if (written <= 0)
    {
        alignedDepthMm.release();
        message = QStringLiteral("没有深度点投影到纹理图内。");
        return false;
    }
    message = QStringLiteral("已写入对齐深度，有效投影 %1。").arg(written);
    return true;
}

cv::Mat RobotDepthColorAligner::renderDepthEdgesOnColor(
    const cv::Mat& colorBgr,
    const cv::Mat& depthMm)
{
    if (colorBgr.empty())
    {
        return {};
    }
    cv::Mat overlay = colorBgr.clone();
    if (depthMm.empty() || depthMm.type() != CV_32FC1
        || depthMm.cols != colorBgr.cols || depthMm.rows != colorBgr.rows)
    {
        return overlay;
    }

    cv::Mat valid = cv::Mat::zeros(depthMm.size(), CV_8UC1);
    cv::Mat filled = cv::Mat::zeros(depthMm.size(), CV_32FC1);
    for (int row = 0; row < depthMm.rows; ++row)
    {
        const float* src = depthMm.ptr<float>(row);
        float* dst = filled.ptr<float>(row);
        uchar* mask = valid.ptr<uchar>(row);
        for (int col = 0; col < depthMm.cols; ++col)
        {
            if (std::isfinite(src[col]) && src[col] > 0.0f)
            {
                dst[col] = src[col];
                mask[col] = 255;
            }
        }
    }

    cv::Mat gradX;
    cv::Mat gradY;
    cv::Sobel(filled, gradX, CV_32F, 1, 0, 3);
    cv::Sobel(filled, gradY, CV_32F, 0, 1, 3);
    cv::Mat magnitude;
    cv::magnitude(gradX, gradY, magnitude);
    for (int row = 0; row < overlay.rows; ++row)
    {
        const float* mag = magnitude.ptr<float>(row);
        const uchar* mask = valid.ptr<uchar>(row);
        cv::Vec3b* pixel = overlay.ptr<cv::Vec3b>(row);
        for (int col = 0; col < overlay.cols; ++col)
        {
            if (mask[col] && mag[col] > 18.0f)
            {
                pixel[col] = cv::Vec3b(0, 255, 255);
            }
        }
    }

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(valid, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);
    cv::drawContours(overlay, contours, -1, cv::Scalar(0, 0, 255), 1);
    return overlay;
}
