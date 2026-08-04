#include "io/RobotUrdfMeshScale.h"

#include <QFile>
#include <QFileInfo>
#include <QRegularExpression>

#include <algorithm>
#include <cmath>

namespace RobotUrdfMeshScale
{
    bool isDefaultMeshScale(const std::array<double, 3>& scale)
    {
        return std::abs(scale[0] - 1.0) < 1.0e-6 &&
               std::abs(scale[1] - 1.0) < 1.0e-6 &&
               std::abs(scale[2] - 1.0) < 1.0e-6;
    }

    double probeObjMaxAbsCoordinate(const QString& meshPath)
    {
        if (meshPath.isEmpty() || !QFileInfo::exists(meshPath))
        {
            return 0.0;
        }

        QFile file(meshPath);
        if (!file.open(QIODevice::ReadOnly | QIODevice::Text))
        {
            return 0.0;
        }

        const QRegularExpression separator(QStringLiteral("\\s+"));
        double maxAbs = 0.0;
        while (!file.atEnd())
        {
            const QString line = QString::fromUtf8(file.readLine()).trimmed();
            if (line.isEmpty() || line[0] != QLatin1Char('v'))
            {
                continue;
            }
            if (line.startsWith(QStringLiteral("vt")) ||
                line.startsWith(QStringLiteral("vn")))
            {
                continue;
            }

            const QStringList parts = line.split(separator, QString::SkipEmptyParts);
            if (parts.size() < 4)
            {
                continue;
            }

            for (int index = 1; index <= 3; ++index)
            {
                bool ok = false;
                const double value = parts[index].toDouble(&ok);
                if (ok)
                {
                    maxAbs = std::max(maxAbs, std::abs(value));
                }
            }
        }
        return maxAbs;
    }

    std::array<double, 3> resolveMeshScaleToUrdfMeters(const RobotArmLinkVisual& visual)
    {
        if (!visual.hasMesh || visual.meshPath.isEmpty())
        {
            return {1.0, 1.0, 1.0};
        }

        if (!isDefaultMeshScale(visual.meshScale))
        {
            return visual.meshScale;
        }

        const double maxAbs = probeObjMaxAbsCoordinate(visual.meshPath);
        if (maxAbs > 10.0)
        {
            return {kMillimeterToUrdfMeter, kMillimeterToUrdfMeter, kMillimeterToUrdfMeter};
        }

        return {1.0, 1.0, 1.0};
    }

    void resolveLinkVisualMeshScale(RobotArmLinkVisual& visual)
    {
        if (!visual.hasMesh || visual.meshPath.isEmpty())
        {
            return;
        }

        visual.meshScale = resolveMeshScaleToUrdfMeters(visual);
    }
}
