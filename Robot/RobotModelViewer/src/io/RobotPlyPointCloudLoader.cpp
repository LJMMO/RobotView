#include "io/RobotPlyPointCloudLoader.h"

#include <QByteArray>
#include <QFile>
#include <QFileInfo>
#include <QRegularExpression>
#include <QTextStream>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <vector>

namespace
{
    enum class PlyPropertyType
    {
        Char,
        UChar,
        Short,
        UShort,
        Int,
        UInt,
        Float,
        Double,
        Unknown
    };

    struct PlyProperty
    {
        QString name;
        PlyPropertyType type = PlyPropertyType::Unknown;
    };

    enum class PlyFormat
    {
        Ascii,
        BinaryLittleEndian,
        Unsupported
    };

    PlyPropertyType parsePropertyType(const QString& token)
    {
        const QString normalized = token.trimmed().toLower();
        if (normalized == QStringLiteral("char") || normalized == QStringLiteral("int8"))
        {
            return PlyPropertyType::Char;
        }
        if (normalized == QStringLiteral("uchar") || normalized == QStringLiteral("uint8"))
        {
            return PlyPropertyType::UChar;
        }
        if (normalized == QStringLiteral("short") || normalized == QStringLiteral("int16"))
        {
            return PlyPropertyType::Short;
        }
        if (normalized == QStringLiteral("ushort") || normalized == QStringLiteral("uint16"))
        {
            return PlyPropertyType::UShort;
        }
        if (normalized == QStringLiteral("int") || normalized == QStringLiteral("int32"))
        {
            return PlyPropertyType::Int;
        }
        if (normalized == QStringLiteral("uint") || normalized == QStringLiteral("uint32"))
        {
            return PlyPropertyType::UInt;
        }
        if (normalized == QStringLiteral("float") || normalized == QStringLiteral("float32"))
        {
            return PlyPropertyType::Float;
        }
        if (normalized == QStringLiteral("double") || normalized == QStringLiteral("float64"))
        {
            return PlyPropertyType::Double;
        }
        return PlyPropertyType::Unknown;
    }

    int propertyTypeSize(PlyPropertyType type)
    {
        switch (type)
        {
        case PlyPropertyType::Char:
        case PlyPropertyType::UChar:
            return 1;
        case PlyPropertyType::Short:
        case PlyPropertyType::UShort:
            return 2;
        case PlyPropertyType::Int:
        case PlyPropertyType::UInt:
        case PlyPropertyType::Float:
            return 4;
        case PlyPropertyType::Double:
            return 8;
        default:
            return 0;
        }
    }

    bool readBinaryValue(const char* data, PlyPropertyType type, double& value)
    {
        switch (type)
        {
        case PlyPropertyType::Char:
            value = static_cast<double>(*reinterpret_cast<const int8_t*>(data));
            return true;
        case PlyPropertyType::UChar:
            value = static_cast<double>(*reinterpret_cast<const uint8_t*>(data));
            return true;
        case PlyPropertyType::Short:
            value = static_cast<double>(*reinterpret_cast<const int16_t*>(data));
            return true;
        case PlyPropertyType::UShort:
            value = static_cast<double>(*reinterpret_cast<const uint16_t*>(data));
            return true;
        case PlyPropertyType::Int:
            value = static_cast<double>(*reinterpret_cast<const int32_t*>(data));
            return true;
        case PlyPropertyType::UInt:
            value = static_cast<double>(*reinterpret_cast<const uint32_t*>(data));
            return true;
        case PlyPropertyType::Float:
            value = static_cast<double>(*reinterpret_cast<const float*>(data));
            return true;
        case PlyPropertyType::Double:
            value = *reinterpret_cast<const double*>(data);
            return true;
        default:
            return false;
        }
    }

    bool parseHeader(
        const QByteArray& headerBytes,
        PlyFormat& format,
        int& vertexCount,
        std::vector<PlyProperty>& vertexProperties,
        QString& errorMessage)
    {
        format = PlyFormat::Unsupported;
        vertexCount = 0;
        vertexProperties.clear();

        if (headerBytes.isEmpty())
        {
            errorMessage = QStringLiteral("PLY 文件为空");
            return false;
        }

        QTextStream stream(headerBytes);
        stream.setCodec("UTF-8");
        if (stream.atEnd())
        {
            errorMessage = QStringLiteral("PLY 文件为空");
            return false;
        }

        const QString magic = stream.readLine().trimmed();
        if (magic != QStringLiteral("ply"))
        {
            errorMessage = QStringLiteral("不是有效的 PLY 文件");
            return false;
        }

        bool inVertexElement = false;
        while (!stream.atEnd())
        {
            const QString line = stream.readLine().trimmed();
            if (line.isEmpty())
            {
                continue;
            }

            if (line == QStringLiteral("end_header"))
            {
                break;
            }

            const QStringList tokens = line.split(QLatin1Char(' '), Qt::SkipEmptyParts);
            if (tokens.isEmpty())
            {
                continue;
            }

            const QString keyword = tokens.front().toLower();
            if (keyword == QStringLiteral("format"))
            {
                if (tokens.size() < 2)
                {
                    errorMessage = QStringLiteral("PLY format 行无效");
                    return false;
                }
                const QString formatToken = tokens.at(1).toLower();
                if (formatToken == QStringLiteral("ascii"))
                {
                    format = PlyFormat::Ascii;
                }
                else if (formatToken == QStringLiteral("binary_little_endian"))
                {
                    format = PlyFormat::BinaryLittleEndian;
                }
                else
                {
                    errorMessage = QStringLiteral("暂不支持的 PLY 格式: %1").arg(formatToken);
                    return false;
                }
            }
            else if (keyword == QStringLiteral("element"))
            {
                if (tokens.size() < 3)
                {
                    continue;
                }
                inVertexElement = tokens.at(1).compare(QStringLiteral("vertex"), Qt::CaseInsensitive) == 0;
                if (inVertexElement)
                {
                    vertexCount = tokens.at(2).toInt();
                }
            }
            else if (keyword == QStringLiteral("property") && inVertexElement)
            {
                if (tokens.size() < 3)
                {
                    continue;
                }

                PlyProperty property;
                property.type = parsePropertyType(tokens.at(1));
                property.name = tokens.at(2).toLower();
                if (property.type == PlyPropertyType::Unknown)
                {
                    errorMessage = QStringLiteral("暂不支持的 PLY 属性类型: %1").arg(tokens.at(1));
                    return false;
                }
                vertexProperties.push_back(property);
            }
        }

        if (format == PlyFormat::Unsupported)
        {
            errorMessage = QStringLiteral("PLY 缺少 format 声明");
            return false;
        }
        if (vertexCount <= 0)
        {
            errorMessage = QStringLiteral("PLY 未包含有效 vertex 元素");
            return false;
        }
        if (vertexProperties.empty())
        {
            errorMessage = QStringLiteral("PLY vertex 未声明属性");
            return false;
        }

        return true;
    }

    int findPropertyIndex(const std::vector<PlyProperty>& properties, const QString& name)
    {
        for (size_t index = 0; index < properties.size(); ++index)
        {
            if (properties[index].name == name)
            {
                return static_cast<int>(index);
            }
        }
        return -1;
    }

    void resolveRgbBytes(
        double red,
        double green,
        double blue,
        bool hasColor,
        uint8_t& outR,
        uint8_t& outG,
        uint8_t& outB)
    {
        if (!hasColor)
        {
            outR = 200;
            outG = 200;
            outB = 200;
            return;
        }

        auto toByte = [](double channel) {
            if (channel <= 1.0)
            {
                channel *= 255.0;
            }
            channel = std::clamp(channel, 0.0, 255.0);
            return static_cast<uint8_t>(channel + 0.5);
        };

        outR = toByte(red);
        outG = toByte(green);
        outB = toByte(blue);
    }

    bool loadAsciiVertices(
        QTextStream& stream,
        int vertexCount,
        const std::vector<PlyProperty>& vertexProperties,
        RobotColoredPointCloud& cloud,
        QString& errorMessage)
    {
        const int xIndex = findPropertyIndex(vertexProperties, QStringLiteral("x"));
        const int yIndex = findPropertyIndex(vertexProperties, QStringLiteral("y"));
        const int zIndex = findPropertyIndex(vertexProperties, QStringLiteral("z"));
        if (xIndex < 0 || yIndex < 0 || zIndex < 0)
        {
            errorMessage = QStringLiteral("PLY 缺少 x/y/z 属性");
            return false;
        }

        const int redIndex = findPropertyIndex(vertexProperties, QStringLiteral("red"));
        const int greenIndex = findPropertyIndex(vertexProperties, QStringLiteral("green"));
        const int blueIndex = findPropertyIndex(vertexProperties, QStringLiteral("blue"));
        int resolvedRedIndex = redIndex;
        int resolvedGreenIndex = greenIndex;
        int resolvedBlueIndex = blueIndex;
        if (resolvedRedIndex < 0)
        {
            resolvedRedIndex = findPropertyIndex(vertexProperties, QStringLiteral("r"));
        }
        if (resolvedGreenIndex < 0)
        {
            resolvedGreenIndex = findPropertyIndex(vertexProperties, QStringLiteral("g"));
        }
        if (resolvedBlueIndex < 0)
        {
            resolvedBlueIndex = findPropertyIndex(vertexProperties, QStringLiteral("b"));
        }
        const bool hasColor = resolvedRedIndex >= 0 && resolvedGreenIndex >= 0 && resolvedBlueIndex >= 0;

        cloud.reserve(vertexCount);

        for (int vertexIndex = 0; vertexIndex < vertexCount; ++vertexIndex)
        {
            while (!stream.atEnd())
            {
                const QString line = stream.readLine().trimmed();
                if (!line.isEmpty())
                {
                    const QStringList values = line.split(QRegularExpression(QStringLiteral("\\s+")), Qt::SkipEmptyParts);
                    if (values.size() < static_cast<int>(vertexProperties.size()))
                    {
                        errorMessage = QStringLiteral("PLY ASCII 顶点数据列数不足");
                        return false;
                    }

                    const double x = values.at(xIndex).toDouble();
                    const double y = values.at(yIndex).toDouble();
                    const double z = values.at(zIndex).toDouble();
                    uint8_t r = 200;
                    uint8_t g = 200;
                    uint8_t b = 200;
                    if (hasColor)
                    {
                        resolveRgbBytes(
                            values.at(resolvedRedIndex).toDouble(),
                            values.at(resolvedGreenIndex).toDouble(),
                            values.at(resolvedBlueIndex).toDouble(),
                            true,
                            r,
                            g,
                            b);
                    }
                    cloud.addPoint(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z), r, g, b);
                    break;
                }
            }
        }

        return !cloud.empty();
    }

    bool loadBinaryVertices(
        const QByteArray& fileData,
        int headerEndOffset,
        int vertexCount,
        const std::vector<PlyProperty>& vertexProperties,
        RobotColoredPointCloud& cloud,
        QString& errorMessage)
    {
        const int xIndex = findPropertyIndex(vertexProperties, QStringLiteral("x"));
        const int yIndex = findPropertyIndex(vertexProperties, QStringLiteral("y"));
        const int zIndex = findPropertyIndex(vertexProperties, QStringLiteral("z"));
        if (xIndex < 0 || yIndex < 0 || zIndex < 0)
        {
            errorMessage = QStringLiteral("PLY 缺少 x/y/z 属性");
            return false;
        }

        const int redIndex = findPropertyIndex(vertexProperties, QStringLiteral("red"));
        const int greenIndex = findPropertyIndex(vertexProperties, QStringLiteral("green"));
        const int blueIndex = findPropertyIndex(vertexProperties, QStringLiteral("blue"));
        int resolvedRedIndex = redIndex;
        int resolvedGreenIndex = greenIndex;
        int resolvedBlueIndex = blueIndex;
        if (resolvedRedIndex < 0)
        {
            resolvedRedIndex = findPropertyIndex(vertexProperties, QStringLiteral("r"));
        }
        if (resolvedGreenIndex < 0)
        {
            resolvedGreenIndex = findPropertyIndex(vertexProperties, QStringLiteral("g"));
        }
        if (resolvedBlueIndex < 0)
        {
            resolvedBlueIndex = findPropertyIndex(vertexProperties, QStringLiteral("b"));
        }
        const bool hasColor = resolvedRedIndex >= 0 && resolvedGreenIndex >= 0 && resolvedBlueIndex >= 0;

        int vertexStride = 0;
        for (const PlyProperty& property : vertexProperties)
        {
            vertexStride += propertyTypeSize(property.type);
        }
        if (vertexStride <= 0)
        {
            errorMessage = QStringLiteral("PLY vertex 属性步长无效");
            return false;
        }

        const int requiredBytes = headerEndOffset + vertexCount * vertexStride;
        if (fileData.size() < requiredBytes)
        {
            errorMessage = QStringLiteral("PLY 二进制数据长度不足");
            return false;
        }

        cloud.reserve(vertexCount);

        const char* cursor = fileData.constData() + headerEndOffset;
        for (int vertexIndex = 0; vertexIndex < vertexCount; ++vertexIndex)
        {
            double x = 0.0;
            double y = 0.0;
            double z = 0.0;
            double red = 0.0;
            double green = 0.0;
            double blue = 0.0;

            int offset = 0;
            for (size_t propertyIndex = 0; propertyIndex < vertexProperties.size(); ++propertyIndex)
            {
                double value = 0.0;
                if (!readBinaryValue(cursor + offset, vertexProperties[propertyIndex].type, value))
                {
                    errorMessage = QStringLiteral("PLY 二进制属性读取失败");
                    return false;
                }

                if (static_cast<int>(propertyIndex) == xIndex)
                {
                    x = value;
                }
                else if (static_cast<int>(propertyIndex) == yIndex)
                {
                    y = value;
                }
                else if (static_cast<int>(propertyIndex) == zIndex)
                {
                    z = value;
                }
                else if (hasColor && static_cast<int>(propertyIndex) == resolvedRedIndex)
                {
                    red = value;
                }
                else if (hasColor && static_cast<int>(propertyIndex) == resolvedGreenIndex)
                {
                    green = value;
                }
                else if (hasColor && static_cast<int>(propertyIndex) == resolvedBlueIndex)
                {
                    blue = value;
                }

                offset += propertyTypeSize(vertexProperties[propertyIndex].type);
            }

            if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
            {
                cursor += vertexStride;
                continue;
            }

            uint8_t r = 200;
            uint8_t g = 200;
            uint8_t b = 200;
            resolveRgbBytes(red, green, blue, hasColor, r, g, b);
            cloud.addPoint(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z), r, g, b);
            cursor += vertexStride;
        }

        return !cloud.empty();
    }

    int findHeaderEndOffset(const QByteArray& fileData)
    {
        const int markerIndex = fileData.indexOf("end_header");
        if (markerIndex < 0)
        {
            return -1;
        }

        int offset = markerIndex + static_cast<int>(std::strlen("end_header"));
        while (offset < fileData.size() &&
               (fileData[offset] == '\r' || fileData[offset] == '\n'))
        {
            ++offset;
        }
        return offset;
    }

    RobotPlyLengthUnit detectUnitFromHeader(const QByteArray& headerOrFileData)
    {
        const int end = findHeaderEndOffset(headerOrFileData);
        const QByteArray header = end > 0 ? headerOrFileData.left(end) : headerOrFileData;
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
        // 法向是方向量，不随长度单位缩放。
    }
}

bool RobotPlyPointCloudLoader::load(
    const QString& filePath,
    RobotColoredPointCloud& cloud,
    QString& errorMessage,
    bool normalizeToMeters,
    QString* unitMessage)
{
    errorMessage.clear();
    cloud.clear();

    if (filePath.isEmpty())
    {
        errorMessage = QStringLiteral("点云路径为空");
        return false;
    }

    QFile file(filePath);
    if (!file.open(QIODevice::ReadOnly))
    {
        errorMessage = QStringLiteral("无法打开点云文件: %1").arg(filePath);
        return false;
    }

    const QByteArray fileData = file.readAll();
    file.close();
    if (fileData.isEmpty())
    {
        errorMessage = QStringLiteral("点云文件为空: %1").arg(filePath);
        return false;
    }

    return loadFromData(fileData, cloud, errorMessage, normalizeToMeters, unitMessage);
}

QString RobotPlyPointCloudLoader::normalizeImportedCloudToMeters(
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
        scaleCloudInPlace(cloud, 0.001f);
        return QStringLiteral("检测到点云单位为 mm，已换算为米（×0.001）以匹配场景 mm 显示");
    }

    return QStringLiteral("检测到点云单位为米，保持原值（显示时再转为 mm）");
}

bool RobotPlyPointCloudLoader::loadFromData(
    const QByteArray& fileData,
    RobotColoredPointCloud& cloud,
    QString& errorMessage,
    bool normalizeToMeters,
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

    const int headerEndOffset = findHeaderEndOffset(fileData);
    if (headerEndOffset < 0)
    {
        errorMessage = QStringLiteral("PLY 缺少 end_header");
        return false;
    }

    PlyFormat format = PlyFormat::Unsupported;
    int vertexCount = 0;
    std::vector<PlyProperty> vertexProperties;
    if (!parseHeader(fileData.left(headerEndOffset), format, vertexCount, vertexProperties, errorMessage))
    {
        return false;
    }

    bool loaded = false;
    if (format == PlyFormat::Ascii)
    {
        QTextStream asciiStream(fileData.mid(headerEndOffset));
        asciiStream.setCodec("UTF-8");
        loaded = loadAsciiVertices(asciiStream, vertexCount, vertexProperties, cloud, errorMessage);
    }
    else
    {
        loaded = loadBinaryVertices(
            fileData,
            headerEndOffset,
            vertexCount,
            vertexProperties,
            cloud,
            errorMessage);
    }

    if (!loaded)
    {
        if (errorMessage.isEmpty())
        {
            errorMessage = QStringLiteral("PLY 未解析到有效顶点");
        }
        return false;
    }

    if (normalizeToMeters)
    {
        const QString message = normalizeImportedCloudToMeters(cloud, fileData);
        if (unitMessage)
        {
            *unitMessage = message;
        }
    }

    return true;
}
