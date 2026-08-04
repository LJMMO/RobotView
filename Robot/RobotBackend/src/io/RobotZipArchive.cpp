#include "io/RobotZipArchive.h"

#include <QDir>
#include <QFileInfo>
#include <QVector>

// 私有头自身不引入 qtguiglobal，需要先拿到 Q_GUI_EXPORT。
#include <QtGui/qtguiglobal.h>

#include <QtGui/private/qzipreader_p.h>
#include <QtGui/private/qzipwriter_p.h>

namespace
{
QString normalizeEntryPath(const QString& entryPath)
{
    QString normalized = QDir::fromNativeSeparators(entryPath).trimmed();
    while (normalized.startsWith(QLatin1Char('/')))
    {
        normalized.remove(0, 1);
    }
    return normalized;
}
}

struct RobotZipWriter::Impl
{
    std::unique_ptr<QZipWriter> writer;
    QString errorString;
    bool closed = false;
};

RobotZipWriter::RobotZipWriter(const QString& filePath)
    : impl_(new Impl)
{
    const QFileInfo info(filePath);
    const QDir parentDir = info.absoluteDir();
    if (!parentDir.exists() && !parentDir.mkpath(QStringLiteral(".")))
    {
        impl_->errorString = QStringLiteral("无法创建目录：%1").arg(parentDir.absolutePath());
        return;
    }

    impl_->writer.reset(new QZipWriter(filePath, QIODevice::WriteOnly | QIODevice::Truncate));
    if (!impl_->writer->isWritable())
    {
        impl_->errorString = QStringLiteral("无法写入文件：%1").arg(filePath);
        impl_->writer.reset();
        return;
    }
    impl_->writer->setCompressionPolicy(QZipWriter::AlwaysCompress);
}

RobotZipWriter::~RobotZipWriter()
{
    close();
}

bool RobotZipWriter::isOpen() const
{
    return impl_->writer != nullptr && !impl_->closed;
}

bool RobotZipWriter::addFile(const QString& entryPath, const QByteArray& data)
{
    if (!isOpen())
    {
        if (impl_->errorString.isEmpty())
        {
            impl_->errorString = QStringLiteral("压缩包已关闭。");
        }
        return false;
    }

    const QString normalized = normalizeEntryPath(entryPath);
    if (normalized.isEmpty())
    {
        impl_->errorString = QStringLiteral("条目路径为空。");
        return false;
    }

    impl_->writer->addFile(normalized, data);
    if (impl_->writer->status() != QZipWriter::NoError)
    {
        impl_->errorString = QStringLiteral("写入条目失败：%1").arg(normalized);
        return false;
    }
    return true;
}

bool RobotZipWriter::addDirectory(const QString& entryPath)
{
    if (!isOpen())
    {
        return false;
    }

    QString normalized = normalizeEntryPath(entryPath);
    if (normalized.isEmpty())
    {
        return false;
    }
    if (!normalized.endsWith(QLatin1Char('/')))
    {
        normalized.append(QLatin1Char('/'));
    }

    impl_->writer->addDirectory(normalized);
    if (impl_->writer->status() != QZipWriter::NoError)
    {
        impl_->errorString = QStringLiteral("写入目录条目失败：%1").arg(normalized);
        return false;
    }
    return true;
}

bool RobotZipWriter::close()
{
    if (impl_->writer == nullptr || impl_->closed)
    {
        return impl_->errorString.isEmpty();
    }

    impl_->writer->close();
    impl_->closed = true;
    if (impl_->writer->status() != QZipWriter::NoError)
    {
        impl_->errorString = QStringLiteral("关闭压缩包时写入失败。");
        return false;
    }
    return true;
}

QString RobotZipWriter::errorString() const
{
    return impl_->errorString;
}

struct RobotZipReader::Impl
{
    std::unique_ptr<QZipReader> reader;
    QStringList fileEntries;
    QString errorString;
};

RobotZipReader::RobotZipReader(const QString& filePath)
    : impl_(new Impl)
{
    if (!QFileInfo::exists(filePath))
    {
        impl_->errorString = QStringLiteral("文件不存在：%1").arg(filePath);
        return;
    }

    impl_->reader.reset(new QZipReader(filePath, QIODevice::ReadOnly));
    if (!impl_->reader->isReadable())
    {
        impl_->errorString = QStringLiteral("无法读取压缩包：%1").arg(filePath);
        impl_->reader.reset();
        return;
    }

    const QVector<QZipReader::FileInfo> infos = impl_->reader->fileInfoList();
    if (infos.isEmpty())
    {
        impl_->errorString = QStringLiteral("压缩包为空或格式无效：%1").arg(filePath);
        impl_->reader.reset();
        return;
    }

    for (const QZipReader::FileInfo& info : infos)
    {
        if (info.isFile)
        {
            impl_->fileEntries.append(info.filePath);
        }
    }
}

RobotZipReader::~RobotZipReader() = default;

bool RobotZipReader::isOpen() const
{
    return impl_->reader != nullptr;
}

bool RobotZipReader::contains(const QString& entryPath) const
{
    return impl_->fileEntries.contains(normalizeEntryPath(entryPath));
}

QByteArray RobotZipReader::fileData(const QString& entryPath, bool* ok) const
{
    if (ok != nullptr)
    {
        *ok = false;
    }
    if (!isOpen())
    {
        return QByteArray();
    }

    const QString normalized = normalizeEntryPath(entryPath);
    if (!impl_->fileEntries.contains(normalized))
    {
        return QByteArray();
    }

    const QByteArray data = impl_->reader->fileData(normalized);
    if (ok != nullptr)
    {
        *ok = impl_->reader->status() == QZipReader::NoError;
    }
    return data;
}

QStringList RobotZipReader::entries() const
{
    return impl_->fileEntries;
}

QStringList RobotZipReader::entriesUnder(const QString& prefix) const
{
    const QString normalized = normalizeEntryPath(prefix);
    if (normalized.isEmpty())
    {
        return impl_->fileEntries;
    }

    QStringList matched;
    for (const QString& entry : impl_->fileEntries)
    {
        if (entry.startsWith(normalized))
        {
            matched.append(entry);
        }
    }
    return matched;
}

QString RobotZipReader::errorString() const
{
    return impl_->errorString;
}
