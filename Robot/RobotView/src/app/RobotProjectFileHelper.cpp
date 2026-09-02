#include "app/RobotProjectFileHelper.h"

#include "app/RobotDocument.h"

#include <QFileInfo>
#include <QList>

namespace RobotProjectFileHelper
{
    QString normalizeProjectPath(const QString& filePath)
    {
        const QString canonicalPath = QFileInfo(filePath).canonicalFilePath();
        return canonicalPath.isEmpty() ? QFileInfo(filePath).absoluteFilePath() : canonicalPath;
    }

    QString ensureJunSuffix(const QString& filePath)
    {
        if (filePath.endsWith(QStringLiteral(".jun"), Qt::CaseInsensitive))
        {
            return filePath;
        }
        return filePath + QStringLiteral(".jun");
    }

    QString canonicalProjectPath(const QString& filePath)
    {
        return normalizeProjectPath(ensureJunSuffix(filePath));
    }

    RobotDocument* findOpenDocumentByPath(const QList<RobotDocument*>& documents, const QString& filePath)
    {
        const QString normalizedPath = normalizeProjectPath(filePath);
        for (RobotDocument* document : documents)
        {
            if (!document || !document->hasProjectPath())
            {
                continue;
            }
            if (QString::compare(
                    normalizeProjectPath(document->currentProjectPath()),
                    normalizedPath,
                    Qt::CaseInsensitive)
                == 0)
            {
                return document;
            }
        }
        return nullptr;
    }
}
