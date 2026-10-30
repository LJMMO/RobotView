#ifndef _ROBOTBACKEND_ZIP_ARCHIVE_H_
#define _ROBOTBACKEND_ZIP_ARCHIVE_H_
#include "RobotExport.h"

#include <QByteArray>
#include <QString>
#include <QStringList>

#include <memory>

// ZIP 容器写入。条目路径统一使用 '/' 分隔的相对路径。
// 具体 zip 后端只出现在实现文件中，替换后端不影响调用方。
class ROBOTBACKEND_API RobotZipWriter
{
public:
    explicit RobotZipWriter(const QString& filePath);
    ~RobotZipWriter();

    RobotZipWriter(const RobotZipWriter&) = delete;
    RobotZipWriter& operator=(const RobotZipWriter&) = delete;

    bool isOpen() const;

    bool addFile(const QString& entryPath, const QByteArray& data);
    bool addDirectory(const QString& entryPath);

    // 关闭并刷新中央目录。析构时会自动调用。
    bool close();

    QString errorString() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

// ZIP 容器读取。
class ROBOTBACKEND_API RobotZipReader
{
public:
    explicit RobotZipReader(const QString& filePath);
    ~RobotZipReader();

    RobotZipReader(const RobotZipReader&) = delete;
    RobotZipReader& operator=(const RobotZipReader&) = delete;

    bool isOpen() const;

    bool contains(const QString& entryPath) const;
    QByteArray fileData(const QString& entryPath, bool* ok = nullptr) const;

    // 全部文件条目（不含目录条目）。
    QStringList entries() const;
    // 指定前缀下的文件条目，prefix 形如 "geometry/"。
    QStringList entriesUnder(const QString& prefix) const;

    QString errorString() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

#endif // _ROBOTBACKEND_ZIP_ARCHIVE_H_
