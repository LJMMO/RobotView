#ifndef _ROBOTPROGRAMEXPORT_POST_PROCESSOR_CATALOG_H_
#define _ROBOTPROGRAMEXPORT_POST_PROCESSOR_CATALOG_H_
#include "RobotExport.h"

#include <QString>
#include <QStringList>
#include <QVector>

struct ROBOTPROGRAMEXPORT_API RobotPostProcessorInfo
{
    QString id;
    QString fileName;
    QString displayName;
    QString programExtension;
    QString moduleName;
    QString className = QStringLiteral("RobotPost");
    QStringList brandKeywords;
    int defaultAxes = 6;
};

class ROBOTPROGRAMEXPORT_API RobotPostProcessorCatalog
{
public:
    explicit RobotPostProcessorCatalog(const QString& postsDirectory = QString());

    bool refresh(QString* errorMessage = nullptr);
    const QVector<RobotPostProcessorInfo>& entries() const { return entries_; }

    RobotPostProcessorInfo findById(const QString& id) const;
    QString defaultPostProcessorIdForArmName(const QString& armName) const;

    static QString postsDirectory();

private:
    static QString readProgramExtension(const QString& filePath);

    QString postsDirectory_;
    QVector<RobotPostProcessorInfo> entries_;
};

#endif // _ROBOTPROGRAMEXPORT_POST_PROCESSOR_CATALOG_H_
