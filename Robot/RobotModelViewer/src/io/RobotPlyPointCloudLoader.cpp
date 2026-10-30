#include "io/RobotPlyPointCloudLoader.h"



#include <QByteArray>

#include <QDir>

#include <QFile>

#include <QFileInfo>

#include <QRegularExpression>

#include <QTemporaryFile>



#include <pcl/io/ply_io.h>

#include <pcl/point_cloud.h>

#include <pcl/point_types.h>



#include <algorithm>

#include <cmath>

#include <filesystem>



#ifdef _WIN32

#ifndef NOMINMAX

#define NOMINMAX

#endif

#include <Windows.h>

#endif



namespace

{

    RobotPlyLengthUnit detectUnitFromHeader(const QByteArray& headerOrFileData)

    {

        const int markerIndex = headerOrFileData.indexOf("end_header");

        const QByteArray header = markerIndex > 0 ? headerOrFileData.left(markerIndex) : headerOrFileData;

        const QString text = QString::fromUtf8(header);



        const QRegularExpression mmPattern(

            QStringLiteral(

                R"((?:^|\s)(?:unit|units|coordinate|coordinates)\s*[:=]?\s*(?:mm|millimeter|millimeters|millimetre|millimetres)\b)"),

            QRegularExpression::CaseInsensitiveOption | QRegularExpression::MultilineOption);

        if (mmPattern.match(text).hasMatch() ||

            text.contains(QStringLiteral("millimeter"), Qt::CaseInsensitive) ||

            text.contains(QStringLiteral("millimetre"), Qt::CaseInsensitive))

        {

            return RobotPlyLengthUnit::Millimeters;

        }



        const QRegularExpression meterPattern(

            QStringLiteral(

                R"((?:^|\s)(?:unit|units|coordinate|coordinates)\s*[:=]?\s*(?:m|meter|meters|metre|metres)\b)"),

            QRegularExpression::CaseInsensitiveOption | QRegularExpression::MultilineOption);

        if (meterPattern.match(text).hasMatch())

        {

            return RobotPlyLengthUnit::Meters;

        }



        return RobotPlyLengthUnit::Auto;

    }



    RobotPlyLengthUnit detectUnitFromExtents(const RobotColoredPointCloud& cloud)

    {

        if (cloud.empty())

        {

            return RobotPlyLengthUnit::Meters;

        }



        float maxAbs = 0.0f;

        const int step = std::max(1, cloud.pointCount() / 20000);

        for (int index = 0; index < cloud.pointCount(); index += step)

        {

            const auto& point = cloud.cloud[static_cast<std::size_t>(index)];

            maxAbs = std::max(maxAbs, std::abs(point.x));

            maxAbs = std::max(maxAbs, std::abs(point.y));

            maxAbs = std::max(maxAbs, std::abs(point.z));

        }



        // 工业机器人工作区：米制坐标通常 < 10；毫米坐标常见为数百~数千。

        return maxAbs > 10.0f ? RobotPlyLengthUnit::Millimeters : RobotPlyLengthUnit::Meters;

    }



    void scaleCloudInPlace(RobotColoredPointCloud& cloud, float scale)

    {

        if (cloud.empty() || std::abs(scale - 1.0f) < 1.0e-12f)

        {

            return;

        }



        for (auto& point : cloud.cloud)

        {

            point.x *= scale;

            point.y *= scale;

            point.z *= scale;

        }

    }



    std::filesystem::path pathFromQString(const QString& filePath)

    {

#ifdef _WIN32

        return std::filesystem::path(filePath.toStdWString());

#else

        return std::filesystem::u8path(filePath.toUtf8().constData());

#endif

    }



    struct TempPlyFile

    {

        std::filesystem::path path;

        ~TempPlyFile()

        {

            if (!path.empty())

            {

                std::error_code error;

                std::filesystem::remove(path, error);

            }

        }

    };



    // PCL 1.12 用窄字符打开文件，Windows 上按系统 ANSI 解释。中文路径先转 ANSI，转不了就复制到临时 ASCII 路径。

    std::string pathForPcl(const std::filesystem::path& path, TempPlyFile& tempFile, QString& errorMessage)

    {

        try

        {

            return path.string();

        }

        catch (const std::exception&)

        {

            const std::filesystem::path destination =

                std::filesystem::temp_directory_path() / "robot_ply_import.ply";

            std::error_code error;

            std::filesystem::copy_file(

                path,

                destination,

                std::filesystem::copy_options::overwrite_existing,

                error);

            if (error)

            {

                errorMessage = QStringLiteral("无法为 PCL 准备点云临时文件");

                return {};

            }

            tempFile.path = destination;

            return destination.string();

        }

    }



    bool loadPclPly(const std::string& nativePath, RobotColoredPointCloud& cloud, QString& errorMessage)

    {

        if (nativePath.empty())

        {

            return false;

        }



        pcl::PointCloud<pcl::PointXYZRGB> loaded;

        const int status = pcl::io::loadPLYFile(nativePath, loaded);

        if (status < 0 || loaded.empty())

        {

            errorMessage = QStringLiteral("PCL 读取 PLY 失败");

            return false;

        }



        cloud.cloud = std::move(loaded);

        cloud.normals.clear();

        return true;

    }

}



bool RobotPlyPointCloudLoader::load(

    const QString& filePath,

    RobotColoredPointCloud& cloud,

    QString& errorMessage,

    bool normalizeToMillimeters,

    QString* unitMessage)

{

    errorMessage.clear();

    cloud.clear();

    if (unitMessage)

    {

        unitMessage->clear();

    }



    if (filePath.isEmpty())

    {

        errorMessage = QStringLiteral("点云路径为空");

        return false;

    }



    const std::filesystem::path path = pathFromQString(filePath);

    if (!std::filesystem::exists(path))

    {

        errorMessage = QStringLiteral("无法打开点云文件: %1").arg(filePath);

        return false;

    }



    QByteArray header;

    QFile headerFile(filePath);

    if (headerFile.open(QIODevice::ReadOnly))

    {

        header = headerFile.read(8192);

        headerFile.close();

    }



    TempPlyFile tempFile;

    const std::string nativePath = pathForPcl(path, tempFile, errorMessage);

    if (!loadPclPly(nativePath, cloud, errorMessage))

    {

        return false;

    }



    if (normalizeToMillimeters)

    {

        const QString message = normalizeImportedCloudToMillimeters(cloud, header);

        if (unitMessage)

        {

            *unitMessage = message;

        }

    }

    return true;

}



QString RobotPlyPointCloudLoader::normalizeImportedCloudToMillimeters(

    RobotColoredPointCloud& cloud,

    const QByteArray& plyHeaderOrFileData,

    RobotPlyLengthUnit preferredUnit)

{

    if (cloud.empty())

    {

        return QStringLiteral("点云为空，跳过单位归一");

    }



    RobotPlyLengthUnit unit = preferredUnit;

    if (unit == RobotPlyLengthUnit::Auto && !plyHeaderOrFileData.isEmpty())

    {

        unit = detectUnitFromHeader(plyHeaderOrFileData);

    }

    if (unit == RobotPlyLengthUnit::Auto)

    {

        unit = detectUnitFromExtents(cloud);

    }



        if (unit == RobotPlyLengthUnit::Millimeters)

        {

            return QStringLiteral("点云已按毫米存储，与场景单位一致");

        }



        scaleCloudInPlace(cloud, 1000.0f);

        return QStringLiteral("检测到点云单位为米，已换算为毫米（×1000）后存储");

}



bool RobotPlyPointCloudLoader::loadFromData(

    const QByteArray& fileData,

    RobotColoredPointCloud& cloud,

    QString& errorMessage,

    bool normalizeToMillimeters,

    QString* unitMessage)

{

    errorMessage.clear();

    cloud.clear();

    if (unitMessage)

    {

        unitMessage->clear();

    }



    if (fileData.isEmpty())

    {

        errorMessage = QStringLiteral("PLY 数据为空");

        return false;

    }



    QTemporaryFile tempFile(QDir::tempPath() + QStringLiteral("/robot_ply_XXXXXX.ply"));

    tempFile.setAutoRemove(true);

    if (!tempFile.open())

    {

        errorMessage = QStringLiteral("无法为 PCL 准备点云临时文件");

        return false;

    }

    if (tempFile.write(fileData) != fileData.size())

    {

        errorMessage = QStringLiteral("无法写入点云临时文件");

        return false;

    }

    tempFile.flush();

    const QString tempPath = tempFile.fileName();

    tempFile.close();



    TempPlyFile converted;

    const std::string nativePath = pathForPcl(pathFromQString(tempPath), converted, errorMessage);

    if (!loadPclPly(nativePath, cloud, errorMessage))

    {

        return false;

    }



    if (normalizeToMillimeters)

    {

        const QString message = normalizeImportedCloudToMillimeters(cloud, fileData);

        if (unitMessage)

        {

            *unitMessage = message;

        }

    }

    return true;

}

