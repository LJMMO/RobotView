#ifndef _ROBOTBACKEND_TRANSFORM3D_H_
#define _ROBOTBACKEND_TRANSFORM3D_H_
#include "RobotExport.h"

#include "core/RobotTypes.h"

#include <array>
#include <vector>

class ROBOTBACKEND_API RobotTransform3d
{
public:
    RobotTransform3d();
    explicit RobotTransform3d(const std::array<double, 16>& matrix);

    static RobotTransform3d identity();
    static RobotTransform3d fromPose(const Pose6d& pose);
    static RobotTransform3d fromUrdfOrigin(
        const std::array<double, 3>& xyz,
        const std::array<double, 3>& rpy);
    static RobotTransform3d fromRt(const std::array<double, 9>& rotation, const std::array<double, 3>& translation);

    Pose6d toPose() const;
    std::array<double, 16> matrix() const;
    std::array<double, 9> rotation() const;
    std::array<double, 3> translation() const;

    RobotTransform3d inverse() const;
    RobotTransform3d multiply(const RobotTransform3d& other) const;

    Point3d transformPoint(const Point3d& point) const;

    QString toString(int precision = 6) const;

private:
    std::array<double, 16> m_{};
};

ROBOTBACKEND_API RobotTransform3d operator*(const RobotTransform3d& lhs, const RobotTransform3d& rhs);

namespace MathUtils
{
    constexpr double kPi = 3.14159265358979323846;
    constexpr double kDegToRad = kPi / 180.0;
    constexpr double kRadToDeg = 180.0 / kPi;

    ROBOTBACKEND_API double degToRad(double degrees);
    ROBOTBACKEND_API double radToDeg(double radians);

    ROBOTBACKEND_API std::array<double, 9> rotationFromEulerZyx(double rx, double ry, double rz);
    // URDF 固定轴 RPY（rad）：R = Rz(yaw) * Ry(pitch) * Rx(roll)
    ROBOTBACKEND_API std::array<double, 9> rotationFromUrdfRpy(double roll, double pitch, double yaw);
    ROBOTBACKEND_API void eulerZyxFromRotation(const std::array<double, 9>& rotation, double& rx, double& ry, double& rz);

    ROBOTBACKEND_API std::array<double, 9> rotationMultiply(const std::array<double, 9>& a, const std::array<double, 9>& b);
    ROBOTBACKEND_API std::array<double, 9> rotationTranspose(const std::array<double, 9>& rotation);
    ROBOTBACKEND_API std::array<double, 3> rotationMultiplyVector(const std::array<double, 9>& rotation, const std::array<double, 3>& vector);

    ROBOTBACKEND_API std::array<double, 9> rodrigues(const std::array<double, 3>& axisAngle);
    ROBOTBACKEND_API void rodriguesToAxisAngle(const std::array<double, 9>& rotation, std::array<double, 3>& axisAngle);

    ROBOTBACKEND_API std::array<double, 9> skewSymmetric(const std::array<double, 3>& vector);
    ROBOTBACKEND_API double vectorNorm(const std::array<double, 3>& vector);
    ROBOTBACKEND_API std::array<double, 3> normalizeVector(const std::array<double, 3>& vector);

    ROBOTBACKEND_API bool solveLinearSystem(std::vector<std::vector<double>> a, std::vector<double> b, std::vector<double>& x);
}

#endif // _ROBOTBACKEND_TRANSFORM3D_H_
