#include "robot/RobotFilePoseProvider.h"

#include <QFile>
#include <QTextStream>

RobotFilePoseProvider::RobotFilePoseProvider(QString filePath)
    : filePath_(std::move(filePath))
{
}

void RobotFilePoseProvider::setFilePath(const QString& filePath)
{
    filePath_ = filePath;
}

QString RobotFilePoseProvider::filePath() const
{
    return filePath_;
}

QString RobotFilePoseProvider::name() const
{
    return QStringLiteral("位姿文件");
}

bool RobotFilePoseProvider::isConnected() const
{
    return !filePath_.isEmpty() && QFile::exists(filePath_);
}

bool RobotFilePoseProvider::readPose(Pose6d& pose, QString& message)
{
    QFile file(filePath_);
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text))
    {
        message = QStringLiteral("无法打开位姿文件: %1").arg(filePath_);
        return false;
    }

    QTextStream stream(&file);
    while (!stream.atEnd())
    {
        const QString line = stream.readLine().trimmed();
        if (line.isEmpty() || line.startsWith('#'))
        {
            continue;
        }

        const QStringList parts = line.split(',', QString::SkipEmptyParts);
        if (parts.size() < 6)
        {
            continue;
        }

        pose.x = parts[0].toDouble();
        pose.y = parts[1].toDouble();
        pose.z = parts[2].toDouble();
        pose.rx = parts[3].toDouble();
        pose.ry = parts[4].toDouble();
        pose.rz = parts[5].toDouble();
        message = QStringLiteral("已从文件读取位姿");
        return true;
    }

    message = QStringLiteral("位姿文件中没有有效数据");
    return false;
}
