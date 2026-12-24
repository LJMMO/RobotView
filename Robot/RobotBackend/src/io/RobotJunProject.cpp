#include "io/RobotJunProject.h"

#include "io/RobotZipArchive.h"

#include <QCoreApplication>
#include <QDateTime>
#include <QDir>
#include <QDirIterator>
#include <QFile>
#include <QFileInfo>
#include <QJsonDocument>
#include <QJsonValue>

namespace RobotJun
{
QString formatTag()
{
    return QStringLiteral("jun");
}

QString fileSuffix()
{
    return QStringLiteral("jun");
}

QString fileDialogFilter()
{
    return QStringLiteral("Robot 工程 (*.jun)");
}

QString manifestEntry()
{
    return QStringLiteral("manifest.json");
}

QString sceneObjectsEntry()
{
    return QStringLiteral("scene/objects.json");
}

QString sceneFloorEntry()
{
    return QStringLiteral("scene/floor.json");
}

QString geometryPrefix()
{
    return QStringLiteral("geometry/");
}

QString devicesPrefix()
{
    return QStringLiteral("devices/");
}

QString devicesEntry()
{
    return QStringLiteral("devices/devices.json");
}

QString programsEntry()
{
    return QStringLiteral("programs/programs.json");
}

QString calibrationEntry()
{
    return QStringLiteral("calibration/handeye.json");
}

QString calibrationBindingsEntry()
{
    return QStringLiteral("calibration/bindings.json");
}

QString yoloSessionEntry()
{
    return QStringLiteral("calibration/yolo.json");
}

QString depthColorAlignEntry()
{
    return QStringLiteral("calibration/depth-color.json");
}

QString commEntry()
{
    return QStringLiteral("comm/signal_graph.json");
}

QString trajectoryEntry()
{
    return QStringLiteral("trajectory/recipe.json");
}

QString sceneSection()
{
    return QStringLiteral("scene");
}

QString deviceSection()
{
    return QStringLiteral("devices");
}

QString programSection()
{
    return QStringLiteral("programs");
}

QString calibrationSection()
{
    return QStringLiteral("calibration");
}

QString commSection()
{
    return QStringLiteral("comm");
}

QString trajectorySection()
{
    return QStringLiteral("trajectory");
}

QString sanitizeEntryName(const QString& name)
{
    QString safe;
    safe.reserve(name.size());
    for (const QChar ch : name)
    {
        if (ch.isLetterOrNumber() || ch == QLatin1Char('-') || ch == QLatin1Char('_') || ch == QLatin1Char('.'))
        {
            safe.append(ch);
        }
        else
        {
            safe.append(QLatin1Char('_'));
        }
    }
    if (safe.isEmpty())
    {
        safe = QStringLiteral("unnamed");
    }
    return safe;
}

QString yoloMaskEntry(const QString& imageKey, int detectionIndex)
{
    return QStringLiteral("calibration/yolo-masks/%1_%2.png")
        .arg(sanitizeEntryName(imageKey))
        .arg(detectionIndex);
}

QString geometryEntryForObject(const QString& objectId, const QString& extension)
{
    QString suffix = extension;
    while (suffix.startsWith(QLatin1Char('.')))
    {
        suffix.remove(0, 1);
    }
    return geometryPrefix() + sanitizeEntryName(objectId) + QLatin1Char('.') + suffix;
}
}

namespace
{
QByteArray jsonToBytes(const QJsonDocument& document)
{
    return document.toJson(QJsonDocument::Indented);
}
}

struct RobotJunProjectWriter::Impl
{
    explicit Impl(const QString& path)
        : filePath(path)
        , zip(path)
    {
    }

    QString filePath;
    RobotZipWriter zip;
    QStringList sections;
    QString errorString;
    bool finished = false;
};

RobotJunProjectWriter::RobotJunProjectWriter(const QString& filePath)
    : impl_(new Impl(filePath))
{
    if (!impl_->zip.isOpen())
    {
        impl_->errorString = impl_->zip.errorString();
    }
}

RobotJunProjectWriter::~RobotJunProjectWriter() = default;

bool RobotJunProjectWriter::isOpen() const
{
    return impl_->zip.isOpen() && !impl_->finished;
}

QString RobotJunProjectWriter::filePath() const
{
    return impl_->filePath;
}

bool RobotJunProjectWriter::putJson(const QString& entryPath, const QJsonObject& object)
{
    return putBlob(entryPath, jsonToBytes(QJsonDocument(object)));
}

bool RobotJunProjectWriter::putJson(const QString& entryPath, const QJsonArray& array)
{
    return putBlob(entryPath, jsonToBytes(QJsonDocument(array)));
}

bool RobotJunProjectWriter::putBlob(const QString& entryPath, const QByteArray& data)
{
    if (!isOpen())
    {
        if (impl_->errorString.isEmpty())
        {
            impl_->errorString = QStringLiteral("工程包未打开或已关闭。");
        }
        return false;
    }

    if (!impl_->zip.addFile(entryPath, data))
    {
        impl_->errorString = impl_->zip.errorString();
        return false;
    }
    return true;
}

bool RobotJunProjectWriter::putFile(const QString& entryPath, const QString& sourceFilePath)
{
    QFile file(sourceFilePath);
    if (!file.open(QIODevice::ReadOnly))
    {
        impl_->errorString = QStringLiteral("无法读取文件：%1").arg(sourceFilePath);
        return false;
    }
    const QByteArray data = file.readAll();
    file.close();
    return putBlob(entryPath, data);
}

bool RobotJunProjectWriter::putDirectory(const QString& entryPrefix, const QString& sourceDirectory)
{
    const QDir root(sourceDirectory);
    if (!root.exists())
    {
        impl_->errorString = QStringLiteral("目录不存在：%1").arg(sourceDirectory);
        return false;
    }

    QString prefix = entryPrefix;
    if (!prefix.isEmpty() && !prefix.endsWith(QLatin1Char('/')))
    {
        prefix.append(QLatin1Char('/'));
    }

    QDirIterator iterator(root.absolutePath(), QDir::Files | QDir::NoDotAndDotDot, QDirIterator::Subdirectories);
    while (iterator.hasNext())
    {
        const QString absolutePath = iterator.next();
        const QString relativePath = root.relativeFilePath(absolutePath);
        if (!putFile(prefix + relativePath, absolutePath))
        {
            return false;
        }
    }
    return true;
}

void RobotJunProjectWriter::markSection(const QString& section)
{
    if (!section.isEmpty() && !impl_->sections.contains(section))
    {
        impl_->sections.append(section);
    }
}

bool RobotJunProjectWriter::finish()
{
    if (impl_->finished)
    {
        return impl_->errorString.isEmpty();
    }
    if (!impl_->zip.isOpen())
    {
        return false;
    }

    QJsonObject manifest;
    manifest.insert(QStringLiteral("format"), RobotJun::formatTag());
    manifest.insert(QStringLiteral("formatVersion"), RobotJun::kFormatVersion);
    manifest.insert(QStringLiteral("appVersion"), QCoreApplication::applicationVersion());
    manifest.insert(QStringLiteral("createdAt"), QDateTime::currentDateTime().toString(Qt::ISODate));
    manifest.insert(QStringLiteral("sections"), QJsonArray::fromStringList(impl_->sections));

    const bool manifestWritten = impl_->zip.addFile(RobotJun::manifestEntry(), jsonToBytes(QJsonDocument(manifest)));
    impl_->finished = true;

    const bool closed = impl_->zip.close();
    if (!manifestWritten || !closed)
    {
        impl_->errorString = impl_->zip.errorString();
        return false;
    }
    return true;
}

QString RobotJunProjectWriter::errorString() const
{
    return impl_->errorString;
}

struct RobotJunProjectReader::Impl
{
    explicit Impl(const QString& path)
        : filePath(path)
        , zip(path)
    {
    }

    QString filePath;
    RobotZipReader zip;
    RobotJunManifest manifest;
    QString errorString;
    bool valid = false;
};

RobotJunProjectReader::RobotJunProjectReader(const QString& filePath)
    : impl_(new Impl(filePath))
{
    if (!impl_->zip.isOpen())
    {
        impl_->errorString = impl_->zip.errorString();
        return;
    }

    bool ok = false;
    const QByteArray manifestBytes = impl_->zip.fileData(RobotJun::manifestEntry(), &ok);
    if (!ok)
    {
        impl_->errorString = QStringLiteral("缺少 %1，不是有效的 .jun 工程包。").arg(RobotJun::manifestEntry());
        return;
    }

    QJsonParseError parseError{};
    const QJsonDocument document = QJsonDocument::fromJson(manifestBytes, &parseError);
    if (parseError.error != QJsonParseError::NoError || !document.isObject())
    {
        impl_->errorString = QStringLiteral("manifest.json 解析失败：%1").arg(parseError.errorString());
        return;
    }

    const QJsonObject object = document.object();
    impl_->manifest.format = object.value(QStringLiteral("format")).toString();
    impl_->manifest.formatVersion = object.value(QStringLiteral("formatVersion")).toInt();
    impl_->manifest.appVersion = object.value(QStringLiteral("appVersion")).toString();
    impl_->manifest.createdAt = object.value(QStringLiteral("createdAt")).toString();
    const QJsonArray sections = object.value(QStringLiteral("sections")).toArray();
    for (const QJsonValue& value : sections)
    {
        impl_->manifest.sections.append(value.toString());
    }

    if (impl_->manifest.format != RobotJun::formatTag())
    {
        impl_->errorString = QStringLiteral("工程包格式标识不匹配：%1").arg(impl_->manifest.format);
        return;
    }
    if (impl_->manifest.formatVersion > RobotJun::kFormatVersion)
    {
        impl_->errorString = QStringLiteral("工程包版本 %1 高于当前软件支持的版本 %2，请升级软件。")
                                 .arg(impl_->manifest.formatVersion)
                                 .arg(RobotJun::kFormatVersion);
        return;
    }

    impl_->valid = true;
}

RobotJunProjectReader::~RobotJunProjectReader() = default;

bool RobotJunProjectReader::isValid() const
{
    return impl_->valid;
}

QString RobotJunProjectReader::filePath() const
{
    return impl_->filePath;
}

const RobotJunManifest& RobotJunProjectReader::manifest() const
{
    return impl_->manifest;
}

bool RobotJunProjectReader::hasSection(const QString& section) const
{
    return impl_->manifest.hasSection(section);
}

bool RobotJunProjectReader::contains(const QString& entryPath) const
{
    return impl_->zip.contains(entryPath);
}

QJsonObject RobotJunProjectReader::jsonObject(const QString& entryPath, bool* ok) const
{
    if (ok != nullptr)
    {
        *ok = false;
    }

    bool readOk = false;
    const QByteArray data = impl_->zip.fileData(entryPath, &readOk);
    if (!readOk)
    {
        return QJsonObject();
    }

    QJsonParseError parseError{};
    const QJsonDocument document = QJsonDocument::fromJson(data, &parseError);
    if (parseError.error != QJsonParseError::NoError || !document.isObject())
    {
        return QJsonObject();
    }

    if (ok != nullptr)
    {
        *ok = true;
    }
    return document.object();
}

QJsonArray RobotJunProjectReader::jsonArray(const QString& entryPath, bool* ok) const
{
    if (ok != nullptr)
    {
        *ok = false;
    }

    bool readOk = false;
    const QByteArray data = impl_->zip.fileData(entryPath, &readOk);
    if (!readOk)
    {
        return QJsonArray();
    }

    QJsonParseError parseError{};
    const QJsonDocument document = QJsonDocument::fromJson(data, &parseError);
    if (parseError.error != QJsonParseError::NoError || !document.isArray())
    {
        return QJsonArray();
    }

    if (ok != nullptr)
    {
        *ok = true;
    }
    return document.array();
}

QByteArray RobotJunProjectReader::blob(const QString& entryPath, bool* ok) const
{
    return impl_->zip.fileData(entryPath, ok);
}

QStringList RobotJunProjectReader::entriesUnder(const QString& prefix) const
{
    return impl_->zip.entriesUnder(prefix);
}

int RobotJunProjectReader::extractTo(
    const QString& prefix,
    const QString& destinationDirectory,
    QString& errorMessage) const
{
    QDir destination(destinationDirectory);
    if (!destination.exists() && !destination.mkpath(QStringLiteral(".")))
    {
        errorMessage = QStringLiteral("无法创建目录：%1").arg(destinationDirectory);
        return -1;
    }

    QString normalizedPrefix = prefix;
    if (!normalizedPrefix.isEmpty() && !normalizedPrefix.endsWith(QLatin1Char('/')))
    {
        normalizedPrefix.append(QLatin1Char('/'));
    }

    int written = 0;
    const QStringList matched = impl_->zip.entriesUnder(normalizedPrefix);
    for (const QString& entry : matched)
    {
        const QString relativePath = entry.mid(normalizedPrefix.size());
        if (relativePath.isEmpty())
        {
            continue;
        }

        const QString targetPath = destination.absoluteFilePath(relativePath);
        const QFileInfo targetInfo(targetPath);
        if (!targetInfo.absoluteDir().exists()
            && !QDir().mkpath(targetInfo.absolutePath()))
        {
            errorMessage = QStringLiteral("无法创建目录：%1").arg(targetInfo.absolutePath());
            return -1;
        }

        bool ok = false;
        const QByteArray data = impl_->zip.fileData(entry, &ok);
        if (!ok)
        {
            errorMessage = QStringLiteral("读取条目失败：%1").arg(entry);
            return -1;
        }

        QFile file(targetPath);
        if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate))
        {
            errorMessage = QStringLiteral("无法写入文件：%1").arg(targetPath);
            return -1;
        }
        file.write(data);
        file.close();
        ++written;
    }
    return written;
}

QString RobotJunProjectReader::errorString() const
{
    return impl_->errorString;
}

QJsonObject robotJunPoseToJson(const Pose6d& pose)
{
    QJsonObject object;
    object.insert(QStringLiteral("x"), pose.x);
    object.insert(QStringLiteral("y"), pose.y);
    object.insert(QStringLiteral("z"), pose.z);
    object.insert(QStringLiteral("rx"), pose.rx);
    object.insert(QStringLiteral("ry"), pose.ry);
    object.insert(QStringLiteral("rz"), pose.rz);
    return object;
}

Pose6d robotJunPoseFromJson(const QJsonObject& object)
{
    Pose6d pose;
    pose.x = object.value(QStringLiteral("x")).toDouble();
    pose.y = object.value(QStringLiteral("y")).toDouble();
    pose.z = object.value(QStringLiteral("z")).toDouble();
    pose.rx = object.value(QStringLiteral("rx")).toDouble();
    pose.ry = object.value(QStringLiteral("ry")).toDouble();
    pose.rz = object.value(QStringLiteral("rz")).toDouble();
    return pose;
}

QJsonArray robotJunTransformToJson(const RobotTransform3d& transform)
{
    const std::array<double, 16> matrix = transform.matrix();
    QJsonArray array;
    for (const double value : matrix)
    {
        array.append(value);
    }
    return array;
}

RobotTransform3d robotJunTransformFromJson(const QJsonArray& array)
{
    if (array.size() != 16)
    {
        return RobotTransform3d::identity();
    }

    std::array<double, 16> matrix{};
    for (int index = 0; index < 16; ++index)
    {
        matrix[static_cast<size_t>(index)] = array.at(index).toDouble();
    }
    return RobotTransform3d(matrix);
}

QJsonObject robotJunVariantMapToJson(const QVariantMap& map)
{
    return QJsonObject::fromVariantMap(map);
}

QVariantMap robotJunVariantMapFromJson(const QJsonObject& object)
{
    return object.toVariantMap();
}
