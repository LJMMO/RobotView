#include "vision/RobotCameraModel.h"

#include "core/RobotTransform3d.h"

#include <QtMath>

#include <cmath>
#include <vector>

void RobotCameraIntrinsics::setImageSize(int width, int height)
{
    cx = width * 0.5;
    cy = height * 0.5;
    fx = fy = qMax(width, height);
}

Point2d RobotCameraIntrinsics::distort(const Point2d& normalized) const
{
    const double r2 = normalized.x * normalized.x + normalized.y * normalized.y;
    const double radial = 1.0 + k1 * r2 + k2 * r2 * r2;
    const double x = normalized.x * radial + 2.0 * p1 * normalized.x * normalized.y + p2 * (r2 + 2.0 * normalized.x * normalized.x);
    const double y = normalized.y * radial + p1 * (r2 + 2.0 * normalized.y * normalized.y) + 2.0 * p2 * normalized.x * normalized.y;
    return {x, y};
}

Point2d RobotCameraIntrinsics::project(const Point3d& point) const
{
    if (std::abs(point.z) < 1e-9)
    {
        return {0, 0};
    }

    const Point2d normalized = {point.x / point.z, point.y / point.z};
    const Point2d distorted = distort(normalized);
    return {
        fx * distorted.x + cx,
        fy * distorted.y + cy
    };
}

namespace
{
    std::vector<Point3d> buildBoardObjectPoints(const BoardParams& board)
    {
        std::vector<Point3d> objectPoints;
        objectPoints.reserve(board.innerCornerCount());
        for (int row = 0; row < board.innerCornerRows(); ++row)
        {
            for (int col = 0; col < board.innerCornerCols(); ++col)
            {
                objectPoints.push_back({
                    col * board.squareSizeMm,
                    row * board.squareSizeMm,
                    0.0
                });
            }
        }
        return objectPoints;
    }

    double computeReprojectionError(
        const RobotCameraIntrinsics& intrinsics,
        const RobotTransform3d& boardInCamera,
        const std::vector<Point3d>& objectPoints,
        const std::vector<Point2d>& imagePoints)
    {
        double total = 0.0;
        for (size_t i = 0; i < objectPoints.size(); ++i)
        {
            const Point3d cameraPoint = boardInCamera.transformPoint(objectPoints[i]);
            const Point2d projected = intrinsics.project(cameraPoint);
            const double dx = projected.x - imagePoints[i].x;
            const double dy = projected.y - imagePoints[i].y;
            total += std::sqrt(dx * dx + dy * dy);
        }
        return total / static_cast<double>(objectPoints.size());
    }

    RobotTransform3d optimizePose(
        const RobotCameraIntrinsics& intrinsics,
        const std::vector<Point3d>& objectPoints,
        const std::vector<Point2d>& imagePoints,
        RobotTransform3d initial)
    {
        RobotTransform3d estimate = initial;
        for (int iter = 0; iter < 40; ++iter)
        {
            std::vector<std::vector<double>> jtJ(6, std::vector<double>(6, 0.0));
            std::vector<double> jtE(6, 0.0);

            for (size_t i = 0; i < objectPoints.size(); ++i)
            {
                const Point3d cameraPoint = estimate.transformPoint(objectPoints[i]);
                if (cameraPoint.z < 1e-6)
                {
                    continue;
                }

                const Point2d projected = intrinsics.project(cameraPoint);
                const double ex = projected.x - imagePoints[i].x;
                const double ey = projected.y - imagePoints[i].y;
                const double invZ = 1.0 / cameraPoint.z;
                const double x = cameraPoint.x * invZ;
                const double y = cameraPoint.y * invZ;

                const double j[2][6] = {
                    {intrinsics.fx * invZ, 0.0, -intrinsics.fx * x * invZ, -intrinsics.fx * x * y, intrinsics.fx * (1 + x * x), -intrinsics.fx * y},
                    {0.0, intrinsics.fy * invZ, -intrinsics.fy * y * invZ, -intrinsics.fy * (1 + y * y), intrinsics.fy * x * y, intrinsics.fy * x}
                };

                for (int r = 0; r < 6; ++r)
                {
                    for (int c = 0; c < 6; ++c)
                    {
                        jtJ[r][c] += j[0][r] * j[0][c] + j[1][r] * j[1][c];
                    }
                    jtE[r] += j[0][r] * ex + j[1][r] * ey;
                }
            }

            std::vector<double> delta;
            if (!MathUtils::solveLinearSystem(jtJ, {-jtE[0], -jtE[1], -jtE[2], -jtE[3], -jtE[4], -jtE[5]}, delta))
            {
                break;
            }

            Pose6d pose = estimate.toPose();
            pose.x += delta[0];
            pose.y += delta[1];
            pose.z += delta[2];
            pose.rx += MathUtils::radToDeg(delta[3]);
            pose.ry += MathUtils::radToDeg(delta[4]);
            pose.rz += MathUtils::radToDeg(delta[5]);
            estimate = RobotTransform3d::fromPose(pose);
        }
        return estimate;
    }
}

RobotPnPSolver::Result RobotPnPSolver::solve(
    const RobotCameraIntrinsics& intrinsics,
    const BoardParams& board,
    const std::vector<Point2d>& imagePoints)
{
    Result result;
    const int expected = board.innerCornerCount();
    if (static_cast<int>(imagePoints.size()) != expected)
    {
        result.message = QStringLiteral("角点数量与标定板参数不匹配。");
        return result;
    }

    const auto objectPoints = buildBoardObjectPoints(board);

    double cx = 0.0;
    double cy = 0.0;
    for (const auto& point : imagePoints)
    {
        cx += point.x;
        cy += point.y;
    }
    cx /= imagePoints.size();
    cy /= imagePoints.size();

    Pose6d initialPose;
    initialPose.x = (cx - intrinsics.cx) * 300.0 / intrinsics.fx;
    initialPose.y = (cy - intrinsics.cy) * 300.0 / intrinsics.fy;
    initialPose.z = 300.0;

    const RobotTransform3d initial = RobotTransform3d::fromPose(initialPose);
    result.boardInCamera = optimizePose(intrinsics, objectPoints, imagePoints, initial);
    result.reprojectionError = computeReprojectionError(intrinsics, result.boardInCamera, objectPoints, imagePoints);
    result.success = result.reprojectionError < 8.0;
    result.message = result.success
        ? QStringLiteral("PnP 解算成功，重投影误差 %1 px").arg(result.reprojectionError, 0, 'f', 3)
        : QStringLiteral("PnP 重投影误差过大: %1 px").arg(result.reprojectionError, 0, 'f', 3);
    return result;
}
