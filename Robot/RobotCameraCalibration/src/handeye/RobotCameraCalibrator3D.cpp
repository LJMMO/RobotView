#include "handeye/RobotCameraCalibrator3D.h"

#include <Eigen/LU>
#include <Eigen/QR>
#include <cmath>
#include <numeric>
#include <Eigen/KroneckerProduct>

namespace handeye
{

namespace
{
    bool isFiniteVector(const Eigen::Vector3d& value)
    {
        return value.allFinite();
    }

    bool isFiniteMatrix3x4(const Eigen::Matrix<double, 3, 4>& value)
    {
        return value.allFinite();
    }
}

void RobotCameraCalibrator3DImpl::inputData(
    std::vector<Eigen::Vector3d>& markerPoints,
    std::vector<Eigen::Matrix<double, 4, 4, Eigen::DontAlign>>& robotPoses,
    HandEyeMode mode)
{
    posePoint_.clear();
    Eigen::Matrix<double, 3, 5> posePoint;
    for (size_t i = 0; i < markerPoints.size(); ++i)
    {
        posePoint.block<3, 4>(0, 0) = robotPoses[i].block<3, 4>(0, 0);
        posePoint(0, 4) = markerPoints[i](0);
        posePoint(1, 4) = markerPoints[i](1);
        posePoint(2, 4) = markerPoints[i](2);

        if (mode == HandEyeMode::EyeInHand)
        {
            posePoint.topLeftCorner<3, 3>() = posePoint.topLeftCorner<3, 3>().transpose().eval();
            posePoint.middleCols<1>(3) = -posePoint.topLeftCorner<3, 3>() * posePoint.middleCols<1>(3);
        }
        posePoint_.push_back(posePoint);
    }
}

bool RobotCameraCalibrator3DImpl::isFiniteResult() const
{
    return isFiniteMatrix3x4(eyeToFixed) && isFiniteVector(pointInFixed);
}

Eigen::Matrix3d RobotCameraCalibrator3DImpl::skew(const Eigen::Vector3d& axis)
{
    Eigen::Matrix3d out;
    out(0, 0) = 0;
    out(0, 1) = -axis(2);
    out(0, 2) = axis(1);
    out(1, 0) = axis(2);
    out(1, 1) = 0;
    out(1, 2) = -axis(0);
    out(2, 0) = -axis(1);
    out(2, 1) = axis(0);
    out(2, 2) = 0;
    return out;
}

Eigen::Matrix<double, 9, 1> RobotCameraCalibrator3DImpl::update()
{
    const int n = static_cast<int>(posePoint_.size());

    const Eigen::Matrix3d rotationBw = eyeToFixed.leftCols<3>();
    const Eigen::AngleAxisd axis(rotationBw);
    const double axisNorm = axis.angle();

    Eigen::Matrix3d qBw;
    if (axisNorm < 1e-8)
    {
        qBw = rotationBw.transpose();
    }
    else
    {
        const Eigen::Matrix3d axisSkew = skew(axisNorm * axis.axis());
        qBw = rotationBw.transpose() *
              (Eigen::MatrixXd::Identity(3, 3) +
               (1.0 / axisNorm / axisNorm) * (1.0 - std::cos(axisNorm)) * axisSkew +
               (1.0 / axisNorm / axisNorm / axisNorm) * (axisNorm - std::sin(axisNorm)) * axisSkew * axisSkew);
    }

    Eigen::Matrix<double, Eigen::Dynamic, 3> j1;
    Eigen::Matrix<double, Eigen::Dynamic, 3> j2;
    Eigen::Matrix<double, Eigen::Dynamic, 3> j3;
    Eigen::Matrix<double, Eigen::Dynamic, 9> j;
    Eigen::Matrix<double, Eigen::Dynamic, 1> f;

    j1.resize(3 * n, 3);
    j2.resize(3 * n, 3);
    j3.resize(3 * n, 3);
    j.resize(3 * n, 9);
    f.resize(3 * n, 1);

    for (int i = 1; i <= n; ++i)
    {
        const Eigen::Matrix3d crossRpW = -rotationBw * skew(posePoint_[i - 1].rightCols<1>()) * qBw;
        j1.block<3, 3>(3 * i - 3, 0) = crossRpW;
        j3.block<3, 3>(3 * i - 3, 0) = posePoint_[i - 1].leftCols<3>();
        f.block<3, 1>(3 * i - 3, 0) =
            -rotationBw * posePoint_[i - 1].rightCols<1>() - eyeToFixed.rightCols<1>() +
            posePoint_[i - 1].leftCols<3>() * pointInFixed + posePoint_[i - 1].middleCols<1>(3);
    }

    j2 = Eigen::MatrixXd::Identity(3, 3).replicate(n, 1);
    j << j1, j2, j3;

    const Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr(j);
    if (!qr.isInvertible())
    {
        return Eigen::Matrix<double, 9, 1>::Zero();
    }

    return qr.solve(f);
}

int RobotCameraCalibrator3DImpl::calibClosedForm()
{
    const int posNum = static_cast<int>(posePoint_.size());

    Eigen::Matrix<double, Eigen::Dynamic, 15> k;
    Eigen::Matrix<double, Eigen::Dynamic, 1> b;
    k.resize(3 * posNum, 15);
    b.resize(3 * posNum, 1);

    for (int i = 1; i <= posNum; ++i)
    {
        k.middleRows<3>(i * 3 - 3)
            << Eigen::kroneckerProduct(
                   posePoint_[i - 1].rightCols<1>().transpose(),
                   Eigen::MatrixXd::Identity(3, 3)),
            Eigen::MatrixXd::Identity(3, 3),
            -posePoint_[i - 1].leftCols<3>();
        b.middleRows<3>(i * 3 - 3) << posePoint_[i - 1].middleCols<1>(3);
    }

    const Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr(k);
    if (qr.rank() < 12)
    {
        return -1;
    }

    const Eigen::Matrix<double, 15, 1> x = qr.solve(b);
    if (!x.allFinite())
    {
        return -2;
    }

    Eigen::Matrix<double, 3, 3> tempX = Eigen::Map<Eigen::Matrix<double, 3, 3>, Eigen::RowMajor>(
        const_cast<double*>(x.topRows<9>().data()), 3, 3);

    eyeToFixed.rightCols<1>() << x.middleRows<3>(9);
    pointInFixed = x.bottomRows<3>();

    Eigen::BDCSVD<Eigen::MatrixXd> svd(tempX, Eigen::ComputeThinU | Eigen::ComputeThinV);
    eyeToFixed.leftCols<3>() = svd.matrixU().block(0, 0, 3, 3) * svd.matrixV().block(0, 0, 3, 3).transpose();
    return isFiniteResult() ? 0 : -3;
}

int RobotCameraCalibrator3DImpl::calibIterative()
{
    Eigen::Matrix<double, 9, 1> x = Eigen::MatrixXd::Ones(9, 1);

    int count = 0;
    while (x.norm() > 1e-10 && count < 100)
    {
        x = update();
        if (!x.allFinite())
        {
            return -1;
        }

        Eigen::Matrix3d rotationBw = eyeToFixed.leftCols<3>();
        const Eigen::AngleAxisd axis(rotationBw);
        Eigen::Vector3d newAngleAxis = axis.angle() * axis.axis() + x.topRows<3>();
        if (newAngleAxis.norm() < 1e-12)
        {
            rotationBw = Eigen::Matrix3d::Identity();
        }
        else
        {
            rotationBw = Eigen::AngleAxisd(newAngleAxis.norm(), newAngleAxis.normalized()).toRotationMatrix();
        }
        eyeToFixed.leftCols<3>() = rotationBw;
        eyeToFixed.rightCols<1>() = eyeToFixed.rightCols<1>() + x.middleRows<3>(3);
        pointInFixed = pointInFixed - x.bottomRows<3>();
        ++count;
    }
    return isFiniteResult() ? 0 : -1;
}

double RobotCameraCalibrator3DImpl::calibrate()
{
    if (posePoint_.size() < 5)
    {
        return -1.0;
    }

    const int closedFormCode = calibClosedForm();
    if (closedFormCode != 0)
    {
        return -10.0 - closedFormCode;
    }
    const int iterativeCode = calibIterative();
    if (iterativeCode != 0)
    {
        return -20.0 - iterativeCode;
    }

    double rmse = 0.0;
    for (size_t i = 0; i < posePoint_.size(); ++i)
    {
        const Eigen::Vector3d error =
            -eyeToFixed.leftCols<3>() * posePoint_[i].rightCols<1>() - eyeToFixed.rightCols<1>() +
            posePoint_[i].leftCols<3>() * pointInFixed + posePoint_[i].middleCols<1>(3);
        rmse += error.norm();
    }

    errorValue_ = rmse / static_cast<double>(posePoint_.size());
    if (!std::isfinite(errorValue_))
    {
        return -30.0;
    }
    return errorValue_;
}

RobotCameraCalibrator3D::RobotCameraCalibrator3D()
    : impl_(new RobotCameraCalibrator3DImpl)
{
}

RobotCameraCalibrator3D::~RobotCameraCalibrator3D()
{
    delete impl_;
    impl_ = nullptr;
}

double RobotCameraCalibrator3D::calibrate(
    std::vector<Eigen::Vector3d>& markerPoints,
    std::vector<Eigen::Matrix<double, 4, 4, Eigen::DontAlign>>& robotPoses,
    HandEyeMode mode,
    Eigen::Matrix4d& transform,
    Eigen::Vector3d& tcp)
{
    lastFailureStage_.clear();
    if (markerPoints.size() != robotPoses.size() || robotPoses.size() < 5)
    {
        lastFailureStage_ = QStringLiteral("输入检查: 样本数量不足或 marker/robot 数量不一致");
        return -1.0;
    }

    impl_->inputData(markerPoints, robotPoses, mode);
    const double out = impl_->calibrate();
    if (out >= 0.0 && std::isfinite(out))
    {
        transform = Eigen::Matrix4d::Identity();
        transform.block<3, 4>(0, 0) = impl_->eyeToFixed;
        tcp = impl_->pointInFixed;

        calibrationErrors_.clear();
        for (size_t i = 0; i < markerPoints.size(); ++i)
        {
            Eigen::Vector3d error;
            if (mode == HandEyeMode::EyeToHand)
            {
                error = -transform.block<3, 3>(0, 0) * markerPoints[i] - transform.block<3, 1>(0, 3) +
                        robotPoses[i].block<3, 3>(0, 0) * tcp + robotPoses[i].block<3, 1>(0, 3);
            }
            else
            {
                error = tcp - (robotPoses[i].block<3, 3>(0, 0) *
                                   (transform.block<3, 3>(0, 0) * markerPoints[i] + transform.block<3, 1>(0, 3)) +
                               robotPoses[i].block<3, 1>(0, 3));
            }
            calibrationErrors_.push_back(error.norm());
        }

        double meanError = 0.0;
        for (double sampleError : calibrationErrors_)
        {
            meanError += sampleError;
        }
        if (!calibrationErrors_.empty())
        {
            meanError /= static_cast<double>(calibrationErrors_.size());
        }
        return meanError;
    }

    if (out <= -10.0 && out > -20.0)
    {
        const int code = static_cast<int>(-out - 10.0);
        if (code == 1)
        {
            lastFailureStage_ = QStringLiteral("闭式解: 线性方程组秩不足 (rank < 12)，样本位姿可能重复或运动不足");
        }
        else if (code == 2)
        {
            lastFailureStage_ = QStringLiteral("闭式解: 求解结果含 NaN/Inf");
        }
        else if (code == 3)
        {
            lastFailureStage_ = QStringLiteral("闭式解: 旋转/平移结果非有限值");
        }
        else
        {
            lastFailureStage_ = QStringLiteral("闭式解: 未知错误 (code=%1)").arg(code);
        }
    }
    else if (out <= -20.0 && out > -30.0)
    {
        lastFailureStage_ = QStringLiteral("迭代优化: 未收敛或结果非有限值");
    }
    else if (out <= -30.0)
    {
        lastFailureStage_ = QStringLiteral("RMSE 计算: 结果非有限值");
    }
    else
    {
        lastFailureStage_ = QStringLiteral("求解器: 未知失败 (code=%1)").arg(out, 0, 'f', 2);
    }
    return -1.0;
}

double RobotCameraCalibrator3D::calibrate(
    std::vector<Eigen::Vector3d>& markerPoints,
    std::vector<RobotPose3D>& robotPoses,
    HandEyeMode mode,
    Eigen::Matrix4d& transform,
    Eigen::Vector3d& tcp)
{
    std::vector<Eigen::Matrix<double, 4, 4, Eigen::DontAlign>> robotPoseMatrices;
    robotPoseMatrices.reserve(robotPoses.size());

    for (auto& pose : robotPoses)
    {
        robotPoseMatrices.push_back(pose.toTransform3D().eigen());
    }

    return calibrate(markerPoints, robotPoseMatrices, mode, transform, tcp);
}

} // namespace handeye
