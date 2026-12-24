#ifndef _ROBOTBACKEND_JUN_PROJECT_H_
#define _ROBOTBACKEND_JUN_PROJECT_H_
#include "RobotExport.h"

#include "core/RobotTransform3d.h"
#include "core/RobotTypes.h"

#include <QByteArray>
#include <QJsonArray>
#include <QJsonObject>
#include <QString>
#include <QStringList>
#include <QVariantMap>

#include <memory>

// .jun 工程包格式约定。
// 文件本体是标准 ZIP，仅把后缀改为 .jun，任何解压软件都能直接打开。
namespace RobotJun
{
constexpr int kFormatVersion = 2;

ROBOTBACKEND_API QString formatTag();
ROBOTBACKEND_API QString fileSuffix();
ROBOTBACKEND_API QString fileDialogFilter();

ROBOTBACKEND_API QString manifestEntry();
ROBOTBACKEND_API QString sceneObjectsEntry();
ROBOTBACKEND_API QString sceneFloorEntry();
ROBOTBACKEND_API QString geometryPrefix();
ROBOTBACKEND_API QString devicesPrefix();
ROBOTBACKEND_API QString devicesEntry();
ROBOTBACKEND_API QString programsEntry();
ROBOTBACKEND_API QString calibrationEntry();
ROBOTBACKEND_API QString calibrationBindingsEntry();
ROBOTBACKEND_API QString yoloSessionEntry();
ROBOTBACKEND_API QString yoloMaskEntry(const QString& imageKey, int detectionIndex);
ROBOTBACKEND_API QString depthColorAlignEntry();
ROBOTBACKEND_API QString commEntry();
ROBOTBACKEND_API QString trajectoryEntry();

// manifest 中记录的 section 标识，用于加载时判断某部分是否存在。
ROBOTBACKEND_API QString sceneSection();
ROBOTBACKEND_API QString deviceSection();
ROBOTBACKEND_API QString programSection();
ROBOTBACKEND_API QString calibrationSection();
ROBOTBACKEND_API QString commSection();
ROBOTBACKEND_API QString trajectorySection();

// 几何条目命名：把对象 id 转成安全的文件名。
ROBOTBACKEND_API QString geometryEntryForObject(const QString& objectId, const QString& extension);
ROBOTBACKEND_API QString sanitizeEntryName(const QString& name);
}

struct ROBOTBACKEND_API RobotJunManifest
{
    QString format;
    int formatVersion = 0;
    QString appVersion;
    QString createdAt;
    QStringList sections;

    bool hasSection(const QString& section) const { return sections.contains(section); }
};

// 写入 .jun 工程包。所有条目先累积在内存中的 zip 流里，finish() 时补上 manifest。
class ROBOTBACKEND_API RobotJunProjectWriter
{
public:
    explicit RobotJunProjectWriter(const QString& filePath);
    ~RobotJunProjectWriter();

    RobotJunProjectWriter(const RobotJunProjectWriter&) = delete;
    RobotJunProjectWriter& operator=(const RobotJunProjectWriter&) = delete;

    bool isOpen() const;
    QString filePath() const;

    bool putJson(const QString& entryPath, const QJsonObject& object);
    bool putJson(const QString& entryPath, const QJsonArray& array);
    bool putBlob(const QString& entryPath, const QByteArray& data);
    bool putFile(const QString& entryPath, const QString& sourceFilePath);
    // 递归打包整个目录，用于内嵌 URDF 包一类的资源目录。
    bool putDirectory(const QString& entryPrefix, const QString& sourceDirectory);

    // 声明本次保存包含了某个 section，写入 manifest。
    void markSection(const QString& section);

    // 写 manifest 并关闭压缩包。必须调用，否则文件不完整。
    bool finish();

    QString errorString() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

// 读取 .jun 工程包。
class ROBOTBACKEND_API RobotJunProjectReader
{
public:
    explicit RobotJunProjectReader(const QString& filePath);
    ~RobotJunProjectReader();

    RobotJunProjectReader(const RobotJunProjectReader&) = delete;
    RobotJunProjectReader& operator=(const RobotJunProjectReader&) = delete;

    bool isValid() const;
    QString filePath() const;
    const RobotJunManifest& manifest() const;
    bool hasSection(const QString& section) const;

    bool contains(const QString& entryPath) const;
    QJsonObject jsonObject(const QString& entryPath, bool* ok = nullptr) const;
    QJsonArray jsonArray(const QString& entryPath, bool* ok = nullptr) const;
    QByteArray blob(const QString& entryPath, bool* ok = nullptr) const;
    QStringList entriesUnder(const QString& prefix) const;

    // 把某前缀下的所有条目解压到目标目录，返回实际写出的文件数（失败返回 -1）。
    int extractTo(const QString& prefix, const QString& destinationDirectory, QString& errorMessage) const;

    QString errorString() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

// 各模块共用的 JSON 转换辅助。
ROBOTBACKEND_API QJsonObject robotJunPoseToJson(const Pose6d& pose);
ROBOTBACKEND_API Pose6d robotJunPoseFromJson(const QJsonObject& object);
ROBOTBACKEND_API QJsonArray robotJunTransformToJson(const RobotTransform3d& transform);
ROBOTBACKEND_API RobotTransform3d robotJunTransformFromJson(const QJsonArray& array);
ROBOTBACKEND_API QJsonObject robotJunVariantMapToJson(const QVariantMap& map);
ROBOTBACKEND_API QVariantMap robotJunVariantMapFromJson(const QJsonObject& object);

#endif // _ROBOTBACKEND_JUN_PROJECT_H_
