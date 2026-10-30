#include "io/RobotArmImporter.h"

#include "core/RobotTransform3d.h"
#include "io/RobotUrdfMeshScale.h"
#include "kinematics/RobotUrdfJoint.h"
#include "model/RobotArmLinkVisual.h"

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QMap>
#include <QRegularExpression>
#include <QSet>
#include <QUuid>
#include <QXmlStreamReader>

#include <array>
#include <algorithm>
#include <cmath>

namespace
{
    constexpr double kUrdfMeterToMm = 1000.0;

    void scalePrismaticLimitsToMm(RobotUrdfJoint& joint)
    {
        if (joint.type != RobotUrdfJointType::Prismatic)
        {
            return;
        }
        joint.minLimit *= kUrdfMeterToMm;
        joint.maxLimit *= kUrdfMeterToMm;
        joint.velocityLimit *= kUrdfMeterToMm;
    }

    bool parseJointType(const QString& text, RobotJointType& outType)
    {
        if (text.compare(QStringLiteral("revolute"), Qt::CaseInsensitive) == 0 ||
            text.compare(QStringLiteral("continuous"), Qt::CaseInsensitive) == 0)
        {
            outType = RobotJointType::Revolute;
            return true;
        }
        if (text.compare(QStringLiteral("prismatic"), Qt::CaseInsensitive) == 0)
        {
            outType = RobotJointType::Prismatic;
            return true;
        }
        return false;
    }

    void parseOriginRpy(
        const QJsonObject& jointObject,
        RobotDhJoint& joint)
    {
        const QJsonObject origin = jointObject.value(QStringLiteral("origin")).toObject();
        const double x = origin.value(QStringLiteral("x")).toDouble(0.0) * kUrdfMeterToMm;
        const double y = origin.value(QStringLiteral("y")).toDouble(0.0) * kUrdfMeterToMm;
        const double z = origin.value(QStringLiteral("z")).toDouble(0.0) * kUrdfMeterToMm;
        const double roll = origin.value(QStringLiteral("roll")).toDouble(0.0);
        const double pitch = origin.value(QStringLiteral("pitch")).toDouble(0.0);
        const double yaw = origin.value(QStringLiteral("yaw")).toDouble(0.0);

        joint.d = z;
        joint.a = std::sqrt(x * x + y * y);
        joint.alpha = roll;
        joint.thetaOffset = yaw;
        if (joint.a < 1e-3 && std::abs(y) > 1e-3)
        {
            joint.a = std::abs(y);
            joint.alpha = pitch;
        }
    }

    double xmlAttrToDouble(const QStringRef& value, double defaultValue)
    {
        if (value.isEmpty())
        {
            return defaultValue;
        }
        bool ok = false;
        const double parsed = value.toDouble(&ok);
        return ok ? parsed : defaultValue;
    }

    bool parseMeshScaleText(const QString& scaleText, std::array<double, 3>& scale)
    {
        scale = {1.0, 1.0, 1.0};
        if (scaleText.isEmpty())
        {
            return false;
        }

        const QRegularExpression separator(QStringLiteral("\\s+"));
        const QStringList parts = scaleText.split(separator, QString::SkipEmptyParts);
        if (parts.isEmpty())
        {
            return false;
        }

        bool ok = false;
        const double first = parts.first().toDouble(&ok);
        if (!ok)
        {
            return false;
        }

        for (int index = 0; index < 3; ++index)
        {
            if (index < parts.size())
            {
                scale[static_cast<size_t>(index)] = parts[index].toDouble(&ok);
                if (!ok)
                {
                    scale[static_cast<size_t>(index)] = first;
                }
            }
            else
            {
                scale[static_cast<size_t>(index)] = first;
            }
            scale[static_cast<size_t>(index)] *= kUrdfMeterToMm;
        }
        return true;
    }

    RobotTransform3d transformFromXyzRpy(const double xyz[3], const double rpy[3])
    {
        return RobotTransform3d::fromUrdfOrigin(
            {xyz[0] * kUrdfMeterToMm, xyz[1] * kUrdfMeterToMm, xyz[2] * kUrdfMeterToMm},
            {rpy[0], rpy[1], rpy[2]});
    }

    void parseXyzRpyText(
        const QString& xyzText,
        const QString& rpyText,
        double xyz[3],
        double rpy[3])
    {
        const QRegularExpression separator(QStringLiteral("\\s+"));
        const QStringList xyzParts = xyzText.split(separator, QString::SkipEmptyParts);
        const QStringList rpyParts = rpyText.split(separator, QString::SkipEmptyParts);
        for (int index = 0; index < 3; ++index)
        {
            xyz[index] = index < xyzParts.size() ? xyzParts[index].toDouble() : 0.0;
            rpy[index] = index < rpyParts.size() ? rpyParts[index].toDouble() : 0.0;
        }
    }

    QString resolveMeshPath(const QString& urdfPath, const QString& filename)
    {
        if (filename.isEmpty())
        {
            return {};
        }

        const QFileInfo urdfInfo(urdfPath);
        QDir packageDir = urdfInfo.absoluteDir();
        if (packageDir.dirName().compare(QStringLiteral("urdf"), Qt::CaseInsensitive) == 0)
        {
            packageDir.cdUp();
        }

        QString resolved = filename.trimmed();
        if (resolved.startsWith(QStringLiteral("package://")))
        {
            resolved = resolved.mid(10);
            const int slashIndex = resolved.indexOf(QLatin1Char('/'));
            if (slashIndex >= 0)
            {
                resolved = resolved.mid(slashIndex + 1);
            }
        }

        if (QFileInfo(resolved).isAbsolute())
        {
            return QDir::cleanPath(resolved);
        }

        const QString fromPackageRoot = QDir::cleanPath(packageDir.absoluteFilePath(resolved));
        if (QFileInfo::exists(fromPackageRoot))
        {
            return fromPackageRoot;
        }

        const QString fromUrdfDir = QDir::cleanPath(urdfInfo.absoluteDir().absoluteFilePath(resolved));
        if (QFileInfo::exists(fromUrdfDir))
        {
            return fromUrdfDir;
        }

        return fromPackageRoot;
    }

    struct UrdfLinkData
    {
        QString name;
        RobotArmLinkVisual visual;
    };

    struct UrdfJointData
    {
        QString name;
        QString type;
        QString parent;
        QString child;
        double xyz[3]{};
        double rpy[3]{};
        double axis[3] = {0.0, 0.0, 1.0};
        double lower = -MathUtils::kPi;
        double upper = MathUtils::kPi;
    };

    void resolvePackageLinkMeshScales(QMap<QString, UrdfLinkData>& linksByName)
    {
        Q_UNUSED(linksByName);
        // 默认 mesh scale（mm/m）延后到 OSG 构建前，与 mesh 解析合并为单次 I/O。
    }

    QDir packageRootDirFromUrdf(const QString& urdfPath)
    {
        QDir packageDir = QFileInfo(urdfPath).absoluteDir();
        if (packageDir.dirName().compare(QStringLiteral("urdf"), Qt::CaseInsensitive) == 0)
        {
            packageDir.cdUp();
        }
        return packageDir;
    }

    void enrichLinkMeshesFromPackage(const QString& urdfPath, QMap<QString, UrdfLinkData>& linksByName)
    {
        const QDir meshesDir(packageRootDirFromUrdf(urdfPath).filePath(QStringLiteral("meshes")));
        if (!meshesDir.exists())
        {
            return;
        }

        const QStringList objFiles = meshesDir.entryList(
            QStringList() << QStringLiteral("*.obj"),
            QDir::Files,
            QDir::Name);

        QMap<QString, QString> meshByLinkName;
        for (const QString& fileName : objFiles)
        {
            meshByLinkName.insert(
                QFileInfo(fileName).completeBaseName().toLower(),
                QDir::cleanPath(meshesDir.filePath(fileName)));
        }

        for (auto it = linksByName.begin(); it != linksByName.end(); ++it)
        {
            UrdfLinkData& linkData = it.value();
            RobotArmLinkVisual& visual = linkData.visual;
            visual.linkName = linkData.name;

            if (visual.hasMesh && QFileInfo::exists(visual.meshPath))
            {
                continue;
            }

            const QString meshPath = meshByLinkName.value(linkData.name.toLower());
            if (meshPath.isEmpty())
            {
                continue;
            }

            visual.meshPath = meshPath;
            visual.hasMesh = true;
            visual.primitive = RobotArmVisualPrimitive::Mesh;
        }
    }

    RobotUrdfJointType parseUrdfJointType(const QString& typeText)
    {
        if (typeText == QStringLiteral("fixed"))
        {
            return RobotUrdfJointType::Fixed;
        }
        if (typeText == QStringLiteral("continuous"))
        {
            return RobotUrdfJointType::Continuous;
        }
        if (typeText == QStringLiteral("prismatic"))
        {
            return RobotUrdfJointType::Prismatic;
        }
        return RobotUrdfJointType::Revolute;
    }

    RobotUrdfJoint sceneJointFromUrdfData(const UrdfJointData& urdfJoint)
    {
        RobotUrdfJoint joint;
        joint.name = urdfJoint.name;
        joint.parentLink = urdfJoint.parent;
        joint.childLink = urdfJoint.child;
        joint.type = parseUrdfJointType(urdfJoint.type);
        joint.origin = transformFromXyzRpy(urdfJoint.xyz, urdfJoint.rpy);
        joint.axis = {urdfJoint.axis[0], urdfJoint.axis[1], urdfJoint.axis[2]};
        joint.minLimit = urdfJoint.lower;
        joint.maxLimit = urdfJoint.upper;
        scalePrismaticLimitsToMm(joint);
        return joint;
    }

    void parseAxisText(const QString& axisText, double axis[3])
    {
        const QRegularExpression separator(QStringLiteral("\\s+"));
        const QStringList parts = axisText.split(separator, QString::SkipEmptyParts);
        for (int index = 0; index < 3; ++index)
        {
            axis[index] = index < parts.size() ? parts[index].toDouble() : 0.0;
        }
        if (std::sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]) < 1.0e-9)
        {
            axis[0] = 0.0;
            axis[1] = 0.0;
            axis[2] = 1.0;
        }
    }

    double estimateLinkLength(const RobotTransform3d& origin)
    {
        const auto translation = origin.translation();
        return std::max(
            50.0,
            std::sqrt(
                translation[0] * translation[0] +
                translation[1] * translation[1] +
                translation[2] * translation[2]));
    }

    bool isActuatedUrdfType(const QString& type)
    {
        return type.compare(QStringLiteral("revolute"), Qt::CaseInsensitive) == 0 ||
               type.compare(QStringLiteral("continuous"), Qt::CaseInsensitive) == 0 ||
               type.compare(QStringLiteral("prismatic"), Qt::CaseInsensitive) == 0;
    }

    bool linkNameEquals(const QString& a, const QString& b)
    {
        return QString::compare(a, b, Qt::CaseInsensitive) == 0;
    }

    bool isChildLink(
        const QMap<QString, UrdfJointData>& jointsByName,
        const QString& linkName)
    {
        for (const UrdfJointData& joint : jointsByName)
        {
            if (linkNameEquals(joint.child, linkName))
            {
                return true;
            }
        }
        return false;
    }

    int countActuatedDescendants(
        const QMap<QString, UrdfJointData>& jointsByName,
        const QString& startLink,
        QSet<QString>& visiting)
    {
        if (visiting.contains(startLink.toLower()))
        {
            return 0;
        }
        visiting.insert(startLink.toLower());

        int best = 0;
        for (const UrdfJointData& joint : jointsByName)
        {
            if (!linkNameEquals(joint.parent, startLink))
            {
                continue;
            }
            const int childScore = countActuatedDescendants(jointsByName, joint.child, visiting);
            const int score = (isActuatedUrdfType(joint.type) ? 1 : 0) + childScore;
            best = std::max(best, score);
        }
        return best;
    }

    bool buildJointChain(
        const QMap<QString, UrdfJointData>& jointsByName,
        const QMap<QString, UrdfLinkData>& linksByName,
        std::vector<UrdfJointData>& orderedJoints)
    {
        QString rootLink;
        for (const UrdfLinkData& link : linksByName)
        {
            if (!isChildLink(jointsByName, link.name))
            {
                rootLink = link.name;
                break;
            }
        }
        if (rootLink.isEmpty() && !linksByName.isEmpty())
        {
            rootLink = linksByName.firstKey();
        }

        QString currentLink = rootLink;
        QSet<QString> usedJoints;
        while (true)
        {
            std::vector<UrdfJointData> candidates;
            for (const UrdfJointData& joint : jointsByName)
            {
                if (usedJoints.contains(joint.name))
                {
                    continue;
                }
                if (linkNameEquals(joint.parent, currentLink))
                {
                    candidates.push_back(joint);
                }
            }
            if (candidates.empty())
            {
                break;
            }

            UrdfJointData nextJoint = candidates.front();
            int bestScore = -1;
            for (const UrdfJointData& candidate : candidates)
            {
                QSet<QString> visiting;
                const int descendantScore =
                    countActuatedDescendants(jointsByName, candidate.child, visiting);
                const int score = (isActuatedUrdfType(candidate.type) ? 1000 : 0) + descendantScore;
                if (score > bestScore)
                {
                    bestScore = score;
                    nextJoint = candidate;
                }
            }

            orderedJoints.push_back(nextJoint);
            usedJoints.insert(nextJoint.name);
            currentLink = nextJoint.child;
        }
        return !orderedJoints.empty();
    }
}

bool RobotArmImporter::importFromFile(
    const QString& filePath,
    std::shared_ptr<RobotArmDevice>& outArm,
    QString* errorMessage)
{
    const QString suffix = QFileInfo(filePath).suffix().toLower();
    if (suffix == QStringLiteral("urdf") || suffix == QStringLiteral("xacro"))
    {
        return importFromUrdfFile(filePath, outArm, errorMessage);
    }
    return importFromJsonFile(filePath, outArm, errorMessage);
}

bool RobotArmImporter::importFromJsonFile(
    const QString& filePath,
    std::shared_ptr<RobotArmDevice>& outArm,
    QString* errorMessage)
{
    QFile file(filePath);
    if (!file.open(QIODevice::ReadOnly))
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("无法打开机械臂配置文件: %1").arg(filePath);
        }
        return false;
    }

    QJsonParseError parseError;
    const QJsonDocument document = QJsonDocument::fromJson(file.readAll(), &parseError);
    if (parseError.error != QJsonParseError::NoError || !document.isObject())
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("机械臂 JSON 解析失败: %1").arg(parseError.errorString());
        }
        return false;
    }

    const QJsonObject root = document.object();
    auto arm = std::make_shared<RobotArmDevice>();
    arm->setId(root.value(QStringLiteral("id")).toString(QUuid::createUuid().toString(QUuid::WithoutBraces)));
    arm->setName(root.value(QStringLiteral("name")).toString(QStringLiteral("机械臂")));
    arm->setSourcePath(filePath);

    std::vector<RobotDhJoint> joints;
    const QJsonArray jointArray = root.value(QStringLiteral("joints")).toArray();
    for (const QJsonValue& value : jointArray)
    {
        const QJsonObject jointObject = value.toObject();
        RobotDhJoint joint;
        joint.name = jointObject.value(QStringLiteral("name")).toString();
        const QString typeText = jointObject.value(QStringLiteral("type")).toString(QStringLiteral("revolute"));
        if (!parseJointType(typeText, joint.type))
        {
            joint.type = RobotJointType::Revolute;
        }
        joint.d = jointObject.value(QStringLiteral("d")).toDouble(0.0) * kUrdfMeterToMm;
        joint.a = jointObject.value(QStringLiteral("a")).toDouble(0.0) * kUrdfMeterToMm;
        joint.alpha = jointObject.value(QStringLiteral("alpha")).toDouble(0.0);
        joint.thetaOffset = jointObject.value(QStringLiteral("thetaOffset")).toDouble(0.0);
        joint.minLimit = jointObject.value(QStringLiteral("min")).toDouble(-MathUtils::kPi);
        joint.maxLimit = jointObject.value(QStringLiteral("max")).toDouble(MathUtils::kPi);
        joint.velocityLimit = jointObject.value(QStringLiteral("velocityLimit")).toDouble(1.0);
        if (joint.type == RobotJointType::Prismatic)
        {
            joint.minLimit *= kUrdfMeterToMm;
            joint.maxLimit *= kUrdfMeterToMm;
            joint.velocityLimit *= kUrdfMeterToMm;
        }
        const double lengthFromFile =
            jointObject.value(QStringLiteral("lengthVisual")).toDouble(0.0) * kUrdfMeterToMm;
        if (jointObject.contains(QStringLiteral("origin")))
        {
            parseOriginRpy(jointObject, joint);
        }
        joint.lengthVisual = lengthFromFile > 0.0
            ? lengthFromFile
            : std::max(50.0, std::max(std::abs(joint.a), std::abs(joint.d)));
        joints.push_back(joint);
    }

    if (joints.empty())
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("机械臂配置未包含任何关节");
        }
        return false;
    }

    arm->setJoints(joints);
    outArm = arm;
    return true;
}

bool RobotArmImporter::importFromUrdfFile(
    const QString& filePath,
    std::shared_ptr<RobotArmDevice>& outArm,
    QString* errorMessage)
{
    QFile file(filePath);
    if (!file.open(QIODevice::ReadOnly))
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("无法打开 URDF 文件: %1").arg(filePath);
        }
        return false;
    }

    QMap<QString, UrdfJointData> jointsByName;
    QMap<QString, UrdfLinkData> linksByName;
    QMap<QString, std::array<double, 4>> materialsByName;
    QString robotName = QStringLiteral("URDF 机械臂");

    auto parseColorRgbaAttribute = [](const QString& text, std::array<double, 4>& rgba) {
        const QStringList parts = text.split(QRegularExpression(QStringLiteral("\\s+")), QString::SkipEmptyParts);
        if (parts.size() < 3)
        {
            return false;
        }
        rgba[0] = parts[0].toDouble();
        rgba[1] = parts[1].toDouble();
        rgba[2] = parts[2].toDouble();
        rgba[3] = parts.size() >= 4 ? parts[3].toDouble() : 1.0;
        return true;
    };

    auto parseMaterialElement = [&](QXmlStreamReader& xmlReader, RobotArmLinkVisual* visualTarget) {
        const QString materialName = xmlReader.attributes().value(QStringLiteral("name")).toString().trimmed();
        std::array<double, 4> rgba = {0.7, 0.7, 0.7, 1.0};
        bool hasRgba = false;
        while (!(xmlReader.isEndElement() && xmlReader.name() == QStringLiteral("material")))
        {
            xmlReader.readNext();
            if (xmlReader.isStartElement() && xmlReader.name() == QStringLiteral("color"))
            {
                hasRgba = parseColorRgbaAttribute(
                    xmlReader.attributes().value(QStringLiteral("rgba")).toString(),
                    rgba);
            }
        }

        if (hasRgba)
        {
            if (!materialName.isEmpty())
            {
                materialsByName.insert(materialName, rgba);
            }
            if (visualTarget)
            {
                visualTarget->hasColor = true;
                visualTarget->colorRgba = rgba;
            }
        }
        else if (visualTarget && !materialName.isEmpty() && materialsByName.contains(materialName))
        {
            visualTarget->hasColor = true;
            visualTarget->colorRgba = materialsByName.value(materialName);
        }
    };

    QXmlStreamReader xml(&file);
    while (!xml.atEnd())
    {
        xml.readNext();
        if (!xml.isStartElement())
        {
            continue;
        }

        if (xml.name() == QStringLiteral("robot"))
        {
            const QStringRef nameRef = xml.attributes().value(QStringLiteral("name"));
            if (!nameRef.isEmpty())
            {
                robotName = nameRef.toString();
            }
        }
        else if (xml.name() == QStringLiteral("material"))
        {
            // robot 级材质定义
            parseMaterialElement(xml, nullptr);
        }
        else if (xml.name() == QStringLiteral("link"))
        {
            UrdfLinkData link;
            link.name = xml.attributes().value(QStringLiteral("name")).toString();
            while (!(xml.isEndElement() && xml.name() == QStringLiteral("link")))
            {
                xml.readNext();
                if (!xml.isStartElement())
                {
                    continue;
                }
                if (xml.name() == QStringLiteral("visual"))
                {
                    while (!(xml.isEndElement() && xml.name() == QStringLiteral("visual")))
                    {
                        xml.readNext();
                        if (!xml.isStartElement())
                        {
                            continue;
                        }
                        if (xml.name() == QStringLiteral("origin"))
                        {
                            double xyz[3]{};
                            double rpy[3]{};
                            parseXyzRpyText(
                                xml.attributes().value(QStringLiteral("xyz")).toString(),
                                xml.attributes().value(QStringLiteral("rpy")).toString(),
                                xyz,
                                rpy);
                            link.visual.meshOrigin = transformFromXyzRpy(xyz, rpy);
                        }
                        else if (xml.name() == QStringLiteral("material"))
                        {
                            parseMaterialElement(xml, &link.visual);
                        }
                        else if (xml.name() == QStringLiteral("geometry"))
                        {
                            while (!(xml.isEndElement() && xml.name() == QStringLiteral("geometry")))
                            {
                                xml.readNext();
                                if (xml.isStartElement() && xml.name() == QStringLiteral("mesh"))
                                {
                                    const QString filename =
                                        xml.attributes().value(QStringLiteral("filename")).toString();
                                    link.visual.meshPath = resolveMeshPath(filePath, filename);
                                    link.visual.hasMesh = !link.visual.meshPath.isEmpty();
                                    if (link.visual.hasMesh)
                                    {
                                        link.visual.primitive = RobotArmVisualPrimitive::Mesh;
                                    }
                                    link.visual.meshScaleSpecified = parseMeshScaleText(
                                        xml.attributes().value(QStringLiteral("scale")).toString(),
                                        link.visual.meshScale);
                                }
                                else if (xml.isStartElement() && xml.name() == QStringLiteral("cylinder"))
                                {
                                    const double length = xmlAttrToDouble(
                                        xml.attributes().value(QStringLiteral("length")),
                                        link.visual.lengthVisual > 0.0 ? link.visual.lengthVisual : 0.08);
                                    const double radius = xmlAttrToDouble(
                                        xml.attributes().value(QStringLiteral("radius")),
                                        length * 0.08);
                                    link.visual.lengthVisual = length * kUrdfMeterToMm;
                                    link.visual.cylinderRadius = radius * kUrdfMeterToMm;
                                    link.visual.primitive = RobotArmVisualPrimitive::Cylinder;
                                }
                            }
                        }
                    }
                }
            }
            link.visual.linkName = link.name;
            linksByName.insert(link.name, link);
        }
        else if (xml.name() == QStringLiteral("joint"))
        {
            UrdfJointData joint;
            joint.name = xml.attributes().value(QStringLiteral("name")).toString();
            joint.type = xml.attributes().value(QStringLiteral("type")).toString();
            while (!(xml.isEndElement() && xml.name() == QStringLiteral("joint")))
            {
                xml.readNext();
                if (!xml.isStartElement())
                {
                    continue;
                }
                if (xml.name() == QStringLiteral("parent"))
                {
                    joint.parent = xml.attributes().value(QStringLiteral("link")).toString().trimmed();
                }
                else if (xml.name() == QStringLiteral("child"))
                {
                    joint.child = xml.attributes().value(QStringLiteral("link")).toString().trimmed();
                }
                else if (xml.name() == QStringLiteral("origin"))
                {
                    parseXyzRpyText(
                        xml.attributes().value(QStringLiteral("xyz")).toString(),
                        xml.attributes().value(QStringLiteral("rpy")).toString(),
                        joint.xyz,
                        joint.rpy);
                }
                else if (xml.name() == QStringLiteral("limit"))
                {
                    joint.lower = xmlAttrToDouble(
                        xml.attributes().value(QStringLiteral("lower")),
                        -MathUtils::kPi);
                    joint.upper = xmlAttrToDouble(
                        xml.attributes().value(QStringLiteral("upper")),
                        MathUtils::kPi);
                }
                else if (xml.name() == QStringLiteral("axis"))
                {
                    parseAxisText(xml.attributes().value(QStringLiteral("xyz")).toString(), joint.axis);
                }
            }
            jointsByName.insert(joint.name, joint);
        }
    }

    if (xml.hasError())
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("URDF 解析失败: %1").arg(xml.errorString());
        }
        return false;
    }

    enrichLinkMeshesFromPackage(filePath, linksByName);
    resolvePackageLinkMeshScales(linksByName);

    std::vector<UrdfJointData> orderedJoints;
    if (!buildJointChain(jointsByName, linksByName, orderedJoints))
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("URDF 中无法构建关节链");
        }
        return false;
    }

    std::vector<RobotUrdfJoint> urdfJoints;
    std::vector<RobotUrdfJoint> urdfSceneJoints;
    std::vector<RobotArmLinkVisual> linkVisuals;
    urdfJoints.reserve(orderedJoints.size());
    urdfSceneJoints.reserve(orderedJoints.size());
    linkVisuals.reserve(orderedJoints.size());

    for (const UrdfJointData& urdfJoint : orderedJoints)
    {
        urdfSceneJoints.push_back(sceneJointFromUrdfData(urdfJoint));
    }

    RobotTransform3d pendingFixedOrigin = RobotTransform3d::identity();
    for (const UrdfJointData& urdfJoint : orderedJoints)
    {
        const RobotUrdfJointType jointType = parseUrdfJointType(urdfJoint.type);
        const RobotTransform3d jointOrigin = transformFromXyzRpy(urdfJoint.xyz, urdfJoint.rpy);
        if (jointType == RobotUrdfJointType::Fixed)
        {
            pendingFixedOrigin = pendingFixedOrigin.multiply(jointOrigin);
            continue;
        }
        if (urdfJoint.type != QStringLiteral("revolute") &&
            urdfJoint.type != QStringLiteral("continuous") &&
            urdfJoint.type != QStringLiteral("prismatic"))
        {
            continue;
        }

        RobotUrdfJoint joint;
        joint.name = urdfJoint.name;
        joint.parentLink = urdfJoint.parent;
        joint.childLink = urdfJoint.child;
        joint.type = jointType;
        joint.origin = pendingFixedOrigin.multiply(jointOrigin);
        pendingFixedOrigin = RobotTransform3d::identity();
        joint.axis = {urdfJoint.axis[0], urdfJoint.axis[1], urdfJoint.axis[2]};
        joint.minLimit = urdfJoint.lower;
        joint.maxLimit = urdfJoint.upper;
        scalePrismaticLimitsToMm(joint);
        urdfJoints.push_back(joint);

        RobotArmLinkVisual visual;
        if (linksByName.contains(urdfJoint.child))
        {
            visual = linksByName.value(urdfJoint.child).visual;
        }
        visual.linkName = urdfJoint.child;
        if (!visual.hasMesh &&
            visual.primitive == RobotArmVisualPrimitive::None &&
            visual.lengthVisual <= 0.0)
        {
            visual.lengthVisual = estimateLinkLength(joint.origin);
            visual.cylinderRadius = 6.0;
            visual.primitive = RobotArmVisualPrimitive::Cylinder;
        }
        linkVisuals.push_back(visual);
    }

    if (urdfJoints.empty())
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("URDF 中未找到可用的 revolute/continuous/prismatic 关节");
        }
        return false;
    }

    QString rootLinkName;
    for (const UrdfLinkData& link : linksByName)
    {
        if (!isChildLink(jointsByName, link.name))
        {
            rootLinkName = link.name;
            break;
        }
    }

    auto arm = std::make_shared<RobotArmDevice>();
    arm->setId(QUuid::createUuid().toString(QUuid::WithoutBraces));
    arm->setName(robotName);
    arm->setSourcePath(filePath);

    QHash<QString, RobotArmLinkVisual> linkVisualsByName;
    for (auto it = linksByName.cbegin(); it != linksByName.cend(); ++it)
    {
        const UrdfLinkData& linkData = it.value();
        if (linkData.visual.hasRenderableGeometry())
        {
            linkVisualsByName.insert(linkData.name, linkData.visual);
        }
    }
    for (const RobotArmLinkVisual& visual : linkVisuals)
    {
        if (visual.hasRenderableGeometry() && !linkVisualsByName.contains(visual.linkName))
        {
            linkVisualsByName.insert(visual.linkName, visual);
        }
    }
    for (const RobotUrdfJoint& joint : urdfJoints)
    {
        if (linkVisualsByName.contains(joint.childLink))
        {
            continue;
        }

        RobotArmLinkVisual fallbackVisual;
        fallbackVisual.linkName = joint.childLink;
        fallbackVisual.lengthVisual = estimateLinkLength(joint.origin);
        fallbackVisual.cylinderRadius = 6.0;
        fallbackVisual.primitive = RobotArmVisualPrimitive::Cylinder;
        linkVisualsByName.insert(joint.childLink, fallbackVisual);
    }
    arm->setUrdfSceneLinks(rootLinkName, linkVisualsByName);
    arm->setUrdfSceneJoints(urdfSceneJoints);
    arm->setUrdfJoints(urdfJoints);
    arm->setLinkVisuals(linkVisuals);
    outArm = arm;
    return true;
}
