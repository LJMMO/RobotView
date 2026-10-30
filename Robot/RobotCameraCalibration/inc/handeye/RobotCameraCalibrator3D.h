#ifndef _ROBOTCAMERACALIBRATION_ROBOT_CAMERA_CALIBRATOR3D_H_
#define _ROBOTCAMERACALIBRATION_ROBOT_CAMERA_CALIBRATOR3D_H_
#include "RobotExport.h"

#include "handeye/RobotHandEyeTypes.h"
#include "handeye/RobotMath.h"
#include "handeye/RobotPose3D.h"

#include <Eigen/Geometry>
#include <QString>
#include <vector>

namespace handeye
{

class ROBOTCAMERACALIBRATION_API RobotCameraCalibrator3DImpl
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    Eigen::Matrix<double, 3, 4> eyeToFixed = Eigen::Matrix<double, 3, 4>::Zero();
    Eigen::Vector3d pointInFixed = Eigen::Vector3d::Zero();

    void inputData(
        std::vector<Eigen::Vector3d>& markerPoints,
        std::vector<Eigen::Matrix<double, 4, 4, Eigen::DontAlign>>& robotPoses,
        HandEyeMode mode);

    Eigen::Matrix3d skew(const Eigen::Vector3d& axis);
    Eigen::Matrix<double, 9, 1> update();
    int calibClosedForm();
    int calibIterative();
    double calibrate();

private:
    bool isFiniteResult() const;
    std::vector<Eigen::Matrix<double, 3, 5>> posePoint_;
    double errorValue_ = 0.0;
};

class ROBOTCAMERACALIBRATION_API RobotCameraCalibrator3D
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    RobotCameraCalibrator3D();
    ~RobotCameraCalibrator3D();

    double calibrate(
        std::vector<Eigen::Vector3d>& markerPoints,
        std::vector<Eigen::Matrix<double, 4, 4, Eigen::DontAlign>>& robotPoses,
        HandEyeMode mode,
        Eigen::Matrix4d& transform,
        Eigen::Vector3d& tcp);

    double calibrate(
        std::vector<Eigen::Vector3d>& markerPoints,
        std::vector<RobotPose3D>& robotPoses,
        HandEyeMode mode,
        Eigen::Matrix4d& transform,
        Eigen::Vector3d& tcp);

    std::vector<double> calibrationErrors() const { return calibrationErrors_; }
    QString lastFailureStage() const { return lastFailureStage_; }

    void setRpyType(
        RPY::RPYType type,
        RPY::ReferenceType ref = RPY::ReferenceType::EXTRINSIC)
    {
        rpyType_ = type;
        refType_ = ref;
    }

private:
    RobotCameraCalibrator3D(const RobotCameraCalibrator3D&) = delete;
    RobotCameraCalibrator3D& operator=(const RobotCameraCalibrator3D&) = delete;

    RobotCameraCalibrator3DImpl* impl_ = nullptr;
    std::vector<double> calibrationErrors_;
    QString lastFailureStage_;
    RPY::RPYType rpyType_ = RPY::RPYType::XYZ;
    RPY::ReferenceType refType_ = RPY::ReferenceType::EXTRINSIC;
};

} // namespace handeye

#endif // _ROBOTCAMERACALIBRATION_ROBOT_CAMERA_CALIBRATOR3D_H_
