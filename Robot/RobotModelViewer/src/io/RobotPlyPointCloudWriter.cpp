#include "io/RobotPlyPointCloudWriter.h"

#include <QFile>
#include <QTextStream>

#include <cstring>

bool RobotPlyPointCloudWriter::save(
    const QString& filePath,
    const RobotColoredPointCloud& cloud,
    QString& errorMessage)
{
    errorMessage.clear();

    const int pointCount = cloud.pointCount();
    if (pointCount <= 0)
    {
        errorMessage = QStringLiteral("点云为空，无法导出");
        return false;
    }

    QFile file(filePath);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text))
    {
        errorMessage = QStringLiteral("无法写入文件: %1").arg(filePath);
        return false;
    }

    QTextStream out(&file);
    out.setRealNumberNotation(QTextStream::FixedNotation);
    out.setRealNumberPrecision(6);

    out << QStringLiteral("ply\n");
    out << QStringLiteral("format ascii 1.0\n");
    out << QStringLiteral("element vertex %1\n").arg(pointCount);
    out << QStringLiteral("property float x\n");
    out << QStringLiteral("property float y\n");
    out << QStringLiteral("property float z\n");
    out << QStringLiteral("property uchar red\n");
    out << QStringLiteral("property uchar green\n");
    out << QStringLiteral("property uchar blue\n");
    out << QStringLiteral("end_header\n");

    for (const auto& point : cloud.cloud)
    {
        out << point.x << ' ' << point.y << ' ' << point.z << ' '
            << static_cast<int>(point.r) << ' '
            << static_cast<int>(point.g) << ' '
            << static_cast<int>(point.b) << '\n';
    }

    return true;
}

bool RobotPlyPointCloudWriter::saveToData(
    const RobotColoredPointCloud& cloud,
    QByteArray& outData,
    QString& errorMessage)
{
    errorMessage.clear();
    outData.clear();

    const int pointCount = cloud.pointCount();
    if (pointCount <= 0)
    {
        errorMessage = QStringLiteral("点云为空，无法写出");
        return false;
    }

    const QByteArray header =
        QStringLiteral(
            "ply\n"
            "format binary_little_endian 1.0\n"
            "element vertex %1\n"
            "property float x\n"
            "property float y\n"
            "property float z\n"
            "property uchar red\n"
            "property uchar green\n"
            "property uchar blue\n"
            "end_header\n")
            .arg(pointCount)
            .toUtf8();

    constexpr int kVertexStride = 3 * static_cast<int>(sizeof(float)) + 3;
    outData.reserve(header.size() + pointCount * kVertexStride);
    outData.append(header);

    char buffer[kVertexStride];
    for (const auto& point : cloud.cloud)
    {
        const float coordinates[3] = { point.x, point.y, point.z };
        std::memcpy(buffer, coordinates, sizeof(coordinates));
        buffer[12] = static_cast<char>(point.r);
        buffer[13] = static_cast<char>(point.g);
        buffer[14] = static_cast<char>(point.b);
        outData.append(buffer, kVertexStride);
    }

    return true;
}
