#include "app/RobotAppPaths.h"

#include <QCoreApplication>
#include <QDir>
#include <QFileInfo>

namespace RobotAppPaths
{
QString textureLibraryDir()
{
    const QDir appDir(QCoreApplication::applicationDirPath());
    return appDir.filePath(QStringLiteral("../resource/textures"));
}

QString yoloResourceDir()
{
    const QDir appDir(QCoreApplication::applicationDirPath());
    return appDir.filePath(QStringLiteral("../resource/yolov8"));
}

QString yoloTestResourceDir()
{
    const QDir appDir(QCoreApplication::applicationDirPath());
    return QDir::cleanPath(appDir.filePath(QStringLiteral("../resource/yolo测试")));
}

QString defaultYoloRgbImagePath()
{
    return QDir(yoloTestResourceDir()).filePath(
        QStringLiteral("rgb_image_20260623_133815_890.png"));
}

QString defaultYoloDepthImagePath()
{
    return QDir(yoloTestResourceDir()).filePath(
        QStringLiteral("depth_image_20260623_133815_890.png"));
}

QString yoloOnnxBrowseDirectory()
{
    return yoloResourceDir();
}

QString findDefaultYoloOnnxFile()
{
    const QDir dir(yoloResourceDir());
    if (!dir.exists())
    {
        return QString();
    }

    const QString preferred = dir.filePath(QStringLiteral("best.onnx"));
    if (QFileInfo::exists(preferred))
    {
        return preferred;
    }

    const QStringList onnxFiles = dir.entryList(
        QStringList() << QStringLiteral("*.onnx"),
        QDir::Files,
        QDir::Name);
    if (onnxFiles.isEmpty())
    {
        return QString();
    }

    return dir.filePath(onnxFiles.first());
}

QString yoloSegModelPath()
{
    return QDir(yoloResourceDir()).filePath(QStringLiteral("best.onnx"));
}

QString yoloDatasetYamlPath()
{
    return QDir(yoloResourceDir()).filePath(QStringLiteral("dataset.yaml"));
}

QString robotsResourceDir()
{
    const QDir appDir(QCoreApplication::applicationDirPath());
    return appDir.filePath(QStringLiteral("../resource/robots"));
}

QString defaultDemoSixAxisUrdfPath()
{
    return QDir(robotsResourceDir()).filePath(QStringLiteral("demo_6dof.urdf"));
}
}
