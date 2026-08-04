#include "core/RobotTransform3d.h"

#include <QStringList>
#include <QtMath>

#include <algorithm>
#include <cmath>

namespace
{
    int index(int row, int col)
    {
        return row * 4 + col;
    }
}

RobotTransform3d::RobotTransform3d()
{
    m_ = {
        1, 0, 0, 0,
        0, 1, 0, 0,
        0, 0, 1, 0,
        0, 0, 0, 1
    };
}

RobotTransform3d::RobotTransform3d(const std::array<double, 16>& matrix)
    : m_(matrix)
{
}

RobotTransform3d RobotTransform3d::identity()
{
    return RobotTransform3d();
}

RobotTransform3d RobotTransform3d::fromPose(const Pose6d& pose)
{
    const auto rotation = MathUtils::rotationFromEulerZyx(
        MathUtils::degToRad(pose.rx),
        MathUtils::degToRad(pose.ry),
        MathUtils::degToRad(pose.rz));

    const std::array<double, 3> translation = {pose.x, pose.y, pose.z};
    return fromRt(rotation, translation);
}

RobotTransform3d RobotTransform3d::fromUrdfOrigin(
    const std::array<double, 3>& xyz,
    const std::array<double, 3>& rpy)
{
    const auto rotation = MathUtils::rotationFromUrdfRpy(rpy[0], rpy[1], rpy[2]);
    return fromRt(rotation, xyz);
}

RobotTransform3d RobotTransform3d::fromRt(
    const std::array<double, 9>& rotation,
    const std::array<double, 3>& translation)
{
    RobotTransform3d transform;
    for (int row = 0; row < 3; ++row)
    {
        for (int col = 0; col < 3; ++col)
        {
            transform.m_[index(row, col)] = rotation[row * 3 + col];
        }
        transform.m_[index(row, 3)] = translation[row];
    }
    transform.m_[index(3, 3)] = 1.0;
    return transform;
}

Pose6d RobotTransform3d::toPose() const
{
    const auto rotation = this->rotation();
    double rx = 0.0;
    double ry = 0.0;
    double rz = 0.0;
    MathUtils::eulerZyxFromRotation(rotation, rx, ry, rz);

    Pose6d pose;
    pose.x = m_[index(0, 3)];
    pose.y = m_[index(1, 3)];
    pose.z = m_[index(2, 3)];
    pose.rx = MathUtils::radToDeg(rx);
    pose.ry = MathUtils::radToDeg(ry);
    pose.rz = MathUtils::radToDeg(rz);
    return pose;
}

std::array<double, 16> RobotTransform3d::matrix() const
{
    return m_;
}

std::array<double, 9> RobotTransform3d::rotation() const
{
    return {
        m_[index(0, 0)], m_[index(0, 1)], m_[index(0, 2)],
        m_[index(1, 0)], m_[index(1, 1)], m_[index(1, 2)],
        m_[index(2, 0)], m_[index(2, 1)], m_[index(2, 2)]
    };
}

std::array<double, 3> RobotTransform3d::translation() const
{
    return {m_[index(0, 3)], m_[index(1, 3)], m_[index(2, 3)]};
}

RobotTransform3d RobotTransform3d::inverse() const
{
    const auto rotation = this->rotation();
    const auto rotationT = MathUtils::rotationTranspose(rotation);
    const auto translation = this->translation();

    const std::array<double, 3> inverseTranslation = {
        -(rotationT[0] * translation[0] + rotationT[3] * translation[1] + rotationT[6] * translation[2]),
        -(rotationT[1] * translation[0] + rotationT[4] * translation[1] + rotationT[7] * translation[2]),
        -(rotationT[2] * translation[0] + rotationT[5] * translation[1] + rotationT[8] * translation[2])
    };

    return fromRt(rotationT, inverseTranslation);
}

RobotTransform3d RobotTransform3d::multiply(const RobotTransform3d& other) const
{
    RobotTransform3d result;
    for (int row = 0; row < 4; ++row)
    {
        for (int col = 0; col < 4; ++col)
        {
            double sum = 0.0;
            for (int k = 0; k < 4; ++k)
            {
                sum += m_[index(row, k)] * other.m_[index(k, col)];
            }
            result.m_[index(row, col)] = sum;
        }
    }
    return result;
}

Point3d RobotTransform3d::transformPoint(const Point3d& point) const
{
    const double x = m_[index(0, 0)] * point.x + m_[index(0, 1)] * point.y + m_[index(0, 2)] * point.z + m_[index(0, 3)];
    const double y = m_[index(1, 0)] * point.x + m_[index(1, 1)] * point.y + m_[index(1, 2)] * point.z + m_[index(1, 3)];
    const double z = m_[index(2, 0)] * point.x + m_[index(2, 1)] * point.y + m_[index(2, 2)] * point.z + m_[index(2, 3)];
    return {x, y, z};
}

QString RobotTransform3d::toString(int precision) const
{
    QStringList rows;
    for (int row = 0; row < 4; ++row)
    {
        QStringList values;
        for (int col = 0; col < 4; ++col)
        {
            values << QString::number(m_[index(row, col)], 'f', precision);
        }
        rows << values.join(' ');
    }
    return rows.join('\n');
}

RobotTransform3d operator*(const RobotTransform3d& lhs, const RobotTransform3d& rhs)
{
    return lhs.multiply(rhs);
}

namespace MathUtils
{
    double degToRad(double degrees)
    {
        return degrees * kDegToRad;
    }

    double radToDeg(double radians)
    {
        return radians * kRadToDeg;
    }

    std::array<double, 9> rotationFromEulerZyx(double rx, double ry, double rz)
    {
        const double cx = std::cos(rx);
        const double sx = std::sin(rx);
        const double cy = std::cos(ry);
        const double sy = std::sin(ry);
        const double cz = std::cos(rz);
        const double sz = std::sin(rz);

        const double r00 = cy * cz;
        const double r01 = sx * sy * cz - cx * sz;
        const double r02 = cx * sy * cz + sx * sz;
        const double r10 = cy * sz;
        const double r11 = sx * sy * sz + cx * cz;
        const double r12 = cx * sy * sz - sx * cz;
        const double r20 = -sy;
        const double r21 = sx * cy;
        const double r22 = cx * cy;

        return {r00, r01, r02, r10, r11, r12, r20, r21, r22};
    }

    std::array<double, 9> rotationFromUrdfRpy(double roll, double pitch, double yaw)
    {
        return rotationFromEulerZyx(roll, pitch, yaw);
    }

    void eulerZyxFromRotation(const std::array<double, 9>& rotation, double& rx, double& ry, double& rz)
    {
        const double r20 = rotation[6];
        const double r21 = rotation[7];
        const double r22 = rotation[8];
        const double r10 = rotation[3];
        const double r00 = rotation[0];
        const double r11 = rotation[4];
        const double r01 = rotation[1];

        ry = std::atan2(-r20, std::sqrt(r00 * r00 + r10 * r10));
        const double cy = std::cos(ry);
        if (std::abs(cy) > 1e-8)
        {
            rz = std::atan2(r10 / cy, r00 / cy);
            rx = std::atan2(r21 / cy, r22 / cy);
        }
        else
        {
            rz = 0.0;
            rx = std::atan2(-r01, r11);
        }
    }

    std::array<double, 9> rotationMultiply(const std::array<double, 9>& a, const std::array<double, 9>& b)
    {
        std::array<double, 9> result{};
        for (int row = 0; row < 3; ++row)
        {
            for (int col = 0; col < 3; ++col)
            {
                double sum = 0.0;
                for (int k = 0; k < 3; ++k)
                {
                    sum += a[row * 3 + k] * b[k * 3 + col];
                }
                result[row * 3 + col] = sum;
            }
        }
        return result;
    }

    std::array<double, 9> rotationTranspose(const std::array<double, 9>& rotation)
    {
        return {
            rotation[0], rotation[3], rotation[6],
            rotation[1], rotation[4], rotation[7],
            rotation[2], rotation[5], rotation[8]
        };
    }

    std::array<double, 3> rotationMultiplyVector(const std::array<double, 9>& rotation, const std::array<double, 3>& vector)
    {
        return {
            rotation[0] * vector[0] + rotation[1] * vector[1] + rotation[2] * vector[2],
            rotation[3] * vector[0] + rotation[4] * vector[1] + rotation[5] * vector[2],
            rotation[6] * vector[0] + rotation[7] * vector[1] + rotation[8] * vector[2]
        };
    }

    std::array<double, 9> rodrigues(const std::array<double, 3>& axisAngle)
    {
        const double angle = vectorNorm(axisAngle);
        if (angle < 1e-12)
        {
            return {1, 0, 0, 0, 1, 0, 0, 0, 1};
        }

        const auto axis = normalizeVector(axisAngle);
        const double c = std::cos(angle);
        const double s = std::sin(angle);
        const double v = 1.0 - c;

        std::array<double, 9> rotation{};
        rotation[0] = c + v * axis[0] * axis[0];
        rotation[1] = v * axis[0] * axis[1] - s * axis[2];
        rotation[2] = v * axis[0] * axis[2] + s * axis[1];
        rotation[3] = v * axis[1] * axis[0] + s * axis[2];
        rotation[4] = c + v * axis[1] * axis[1];
        rotation[5] = v * axis[1] * axis[2] - s * axis[0];
        rotation[6] = v * axis[2] * axis[0] - s * axis[1];
        rotation[7] = v * axis[2] * axis[1] + s * axis[0];
        rotation[8] = c + v * axis[2] * axis[2];
        return rotation;
    }

    void rodriguesToAxisAngle(const std::array<double, 9>& rotation, std::array<double, 3>& axisAngle)
    {
        const double trace = rotation[0] + rotation[4] + rotation[8];
        const double angle = std::acos(std::clamp((trace - 1.0) * 0.5, -1.0, 1.0));
        if (angle < 1e-12)
        {
            axisAngle = {0, 0, 0};
            return;
        }

        std::array<double, 3> axis = {
            rotation[7] - rotation[5],
            rotation[2] - rotation[6],
            rotation[3] - rotation[1]
        };
        axis = normalizeVector(axis);
        axisAngle = {axis[0] * angle, axis[1] * angle, axis[2] * angle};
    }

    std::array<double, 9> skewSymmetric(const std::array<double, 3>& vector)
    {
        return {
            0.0, -vector[2], vector[1],
            vector[2], 0.0, -vector[0],
            -vector[1], vector[0], 0.0
        };
    }

    double vectorNorm(const std::array<double, 3>& vector)
    {
        return std::sqrt(vector[0] * vector[0] + vector[1] * vector[1] + vector[2] * vector[2]);
    }

    std::array<double, 3> normalizeVector(const std::array<double, 3>& vector)
    {
        const double norm = vectorNorm(vector);
        if (norm < 1e-12)
        {
            return {0, 0, 0};
        }

        return {vector[0] / norm, vector[1] / norm, vector[2] / norm};
    }

    bool solveLinearSystem(std::vector<std::vector<double>> a, std::vector<double> b, std::vector<double>& x)
    {
        const int n = static_cast<int>(b.size());
        if (n == 0 || static_cast<int>(a.size()) != n)
        {
            return false;
        }

        for (int col = 0; col < n; ++col)
        {
            int pivot = col;
            for (int row = col + 1; row < n; ++row)
            {
                if (std::abs(a[row][col]) > std::abs(a[pivot][col]))
                {
                    pivot = row;
                }
            }

            if (std::abs(a[pivot][col]) < 1e-12)
            {
                return false;
            }

            if (pivot != col)
            {
                std::swap(a[pivot], a[col]);
                std::swap(b[pivot], b[col]);
            }

            const double divisor = a[col][col];
            for (int j = col; j < n; ++j)
            {
                a[col][j] /= divisor;
            }
            b[col] /= divisor;

            for (int row = 0; row < n; ++row)
            {
                if (row == col)
                {
                    continue;
                }
                const double factor = a[row][col];
                for (int j = col; j < n; ++j)
                {
                    a[row][j] -= factor * a[col][j];
                }
                b[row] -= factor * b[col];
            }
        }

        x = b;
        return true;
    }
}
