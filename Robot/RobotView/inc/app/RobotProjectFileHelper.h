#ifndef _ROBOTVIEW_PROJECT_FILE_HELPER_H_
#define _ROBOTVIEW_PROJECT_FILE_HELPER_H_

#include <QList>
#include <QString>

class RobotDocument;

namespace RobotProjectFileHelper
{
    QString normalizeProjectPath(const QString& filePath);
    QString ensureJunSuffix(const QString& filePath);
    QString canonicalProjectPath(const QString& filePath);

    RobotDocument* findOpenDocumentByPath(const QList<RobotDocument*>& documents, const QString& filePath);
}

#endif // _ROBOTVIEW_PROJECT_FILE_HELPER_H_
