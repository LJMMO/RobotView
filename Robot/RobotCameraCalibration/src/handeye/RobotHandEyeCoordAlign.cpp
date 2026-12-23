#include "handeye/RobotHandEyeCoordAlign.h"



#include "handeye/RobotPose3D.h"

#include "io/RobotCalibrationResultStore.h"



#include <Eigen/Dense>



#include <QFile>

#include <QJsonArray>

#include <QJsonDocument>

#include <QJsonObject>



namespace

{

    RobotTransform3d transformFromJsonMatrix(const QJsonArray& array)

    {

        if (array.size() != 16)

        {

            return RobotTransform3d::identity();

        }

        std::array<double, 16> values{};

        for (int index = 0; index < 16; ++index)

        {

            values[static_cast<size_t>(index)] = array.at(index).toDouble();

        }

        return RobotTransform3d(values);

    }



    void mapRobotEulerType(

        RobotEulerType type,

        handeye::RPY::RPYType& rpyType,

        handeye::RPY::ReferenceType& refType)

    {

        refType = handeye::RPY::ReferenceType::EXTRINSIC;

        switch (type)

        {

        case RobotEulerType::DynamicRxRyRz:

            rpyType = handeye::RPY::RPYType::XYZ;

            refType = handeye::RPY::ReferenceType::INTRINSIC;

            break;

        case RobotEulerType::FixedRxRzRy:

            rpyType = handeye::RPY::RPYType::XZY;

            break;

        case RobotEulerType::DynamicRxRzRy:

            rpyType = handeye::RPY::RPYType::XZY;

            refType = handeye::RPY::ReferenceType::INTRINSIC;

            break;

        case RobotEulerType::FixedRyRxRz:

            rpyType = handeye::RPY::RPYType::YXZ;

            break;

        case RobotEulerType::DynamicRyRxRz:

            rpyType = handeye::RPY::RPYType::YXZ;

            refType = handeye::RPY::ReferenceType::INTRINSIC;

            break;

        case RobotEulerType::FixedRyRzRx:

            rpyType = handeye::RPY::RPYType::YZX;

            break;

        case RobotEulerType::DynamicRyRzRx:

            rpyType = handeye::RPY::RPYType::YZX;

            refType = handeye::RPY::ReferenceType::INTRINSIC;

            break;

        case RobotEulerType::FixedRzRxRy:

            rpyType = handeye::RPY::RPYType::ZXY;

            break;

        case RobotEulerType::DynamicRzRxRy:

            rpyType = handeye::RPY::RPYType::ZXY;

            refType = handeye::RPY::ReferenceType::INTRINSIC;

            break;

        case RobotEulerType::FixedRzRyRx:

            rpyType = handeye::RPY::RPYType::ZYX;

            break;

        case RobotEulerType::DynamicRzRyRx:

            rpyType = handeye::RPY::RPYType::ZYX;

            refType = handeye::RPY::ReferenceType::INTRINSIC;

            break;

        case RobotEulerType::RotationVector:

            rpyType = handeye::RPY::RPYType::ROT_VECTOR;

            break;

        case RobotEulerType::FixedRxRyRz:

        default:

            rpyType = handeye::RPY::RPYType::XYZ;

            break;

        }

    }




    RobotTransform3d transformFromJsonMatrixValue(const QJsonValue& value)
    {
        if (!value.isArray())
        {
            return RobotTransform3d::identity();
        }
        const QJsonArray array = value.toArray();
        if (array.size() == 16)
        {
            return transformFromJsonMatrix(array);
        }
        if (array.size() != 4)
        {
            return RobotTransform3d::identity();
        }

        std::array<double, 16> values{};
        for (int row = 0; row < 4; ++row)
        {
            const QJsonArray rowArray = array.at(row).toArray();
            if (rowArray.size() != 4)
            {
                return RobotTransform3d::identity();
            }
            for (int col = 0; col < 4; ++col)
            {
                values[static_cast<size_t>(row * 4 + col)] = rowArray.at(col).toDouble();
            }
        }
        return RobotTransform3d(values);
    }

    RobotTransform3d transformFromEigen(const Eigen::Matrix4d& matrix)

    {

        std::array<double, 16> values{};

        for (int row = 0; row < 4; ++row)

        {

            for (int col = 0; col < 4; ++col)

            {

                values[static_cast<size_t>(row * 4 + col)] = matrix(row, col);

            }

        }

        return RobotTransform3d(values);

    }

}



bool RobotHandEyeCoordAlign::loadFromFile(
    const QString& filePath,
    RobotHandEyeCalibrationData& data,
    QString* errorMessage)
{
    data = RobotHandEyeCalibrationData{};
    data.sourcePath = filePath;

    QFile file(filePath);
    if (!file.open(QIODevice::ReadOnly))
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("未找到手眼标定结果: %1").arg(filePath);
        }
        return false;
    }

    QJsonParseError parseError;
    const QJsonDocument document = QJsonDocument::fromJson(file.readAll(), &parseError);
    if (parseError.error != QJsonParseError::NoError || !document.isObject())
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("手眼标定 JSON 解析失败: %1").arg(parseError.errorString());
        }
        return false;
    }

    const QJsonObject root = document.object();
    const QString typeText = root.contains(QStringLiteral("install_type"))
        ? root.value(QStringLiteral("install_type")).toString()
        : root.value(QStringLiteral("calibrationType")).toString();
    data.calibrationType = calibrationTypeFromString(typeText);

    if (root.contains(QStringLiteral("resultMatrix")))
    {
        data.storedTransform = transformFromJsonMatrix(root.value(QStringLiteral("resultMatrix")).toArray());
    }
    else if (root.contains(QStringLiteral("transformation_matrix")))
    {
        data.storedTransform = transformFromJsonMatrixValue(root.value(QStringLiteral("transformation_matrix")));
    }

    const bool hasEuler = root.contains(QStringLiteral("eulerType"))
        && root.value(QStringLiteral("eulerType")).isString();
    const bool hasInvert = root.contains(QStringLiteral("invertRobot"))
        && root.value(QStringLiteral("invertRobot")).isBool();
    data.hasPoseConvention = hasEuler && hasInvert;
    if (data.hasPoseConvention)
    {
        data.solvedEulerType = robotEulerTypeFromString(root.value(QStringLiteral("eulerType")).toString());
        data.invertRobotPose = root.value(QStringLiteral("invertRobot")).toBool();
    }
    else if (root.contains(QStringLiteral("install_type"))
        || root.contains(QStringLiteral("transformation_matrix")))
    {
        // 梅卡眼在手外：矩阵是 T_基座←相机。FANUC 为 Rz(W)Ry(P)Rx(R)，对应 ZYX 内旋。
        data.hasPoseConvention = true;
        data.solvedEulerType = RobotEulerType::DynamicRzRyRx;
        data.invertRobotPose = false;
    }

    data.loaded = true;
    data.message = root.value(QStringLiteral("message")).toString();
    return true;
}

bool RobotHandEyeCoordAlign::loadLatest(RobotHandEyeCalibrationData& data, QString* errorMessage)
{
    return loadFromFile(RobotCalibrationResultStore::latestResultFilePath(), data, errorMessage);
}

RobotTransform3d RobotHandEyeCoordAlign::storedTransformMm(const RobotTransform3d& storedTransform)

{

    return storedTransform;

}



RobotTransform3d RobotHandEyeCoordAlign::cameraToRobotBase(

    const RobotHandEyeCalibrationData& data,

    const RobotTransform3d& gripperInBaseMm)

{

    if (!data.loaded)

    {

        return RobotTransform3d::identity();

    }



    const RobotTransform3d storedMm = storedTransformMm(data.storedTransform);

    if (data.calibrationType == CalibrationType::EyeToHand)

    {

        return storedMm;

    }



    return gripperInBaseMm.multiply(storedMm);

}



RobotTransform3d RobotHandEyeCoordAlign::baseTransformForCameraAlignedScene(

    const RobotHandEyeCalibrationData& data,

    const RobotTransform3d& gripperInBaseMm)

{

    return cameraToRobotBase(data, gripperInBaseMm).inverse();

}



RobotTransform3d RobotHandEyeCoordAlign::openCvCameraToOsgDisplay()

{

    Pose6d flip;

    flip.rx = 180.0;

    return RobotTransform3d::fromPose(flip);

}



RobotTransform3d RobotHandEyeCoordAlign::gripperInBase(

    const Pose6d& pose,

    RobotEulerType eulerType,

    bool invertRobot)

{

    handeye::RPY::RPYType rpyType = handeye::RPY::RPYType::XYZ;

    handeye::RPY::ReferenceType refType = handeye::RPY::ReferenceType::EXTRINSIC;

    mapRobotEulerType(eulerType, rpyType, refType);

    const handeye::RPY rpy(pose.rx, pose.ry, pose.rz, rpyType, refType);

    const handeye::RobotPose3D robotPose(handeye::Vector3D(pose.x, pose.y, pose.z), rpy);

    RobotTransform3d transform = transformFromEigen(robotPose.toTransform3D().eigen());

    if (invertRobot)

    {

        transform = transform.inverse();

    }

    return transform;

}



RobotTransform3d RobotHandEyeCoordAlign::gripperInBaseMm(

    const Pose6d& pose,

    RobotEulerType eulerType,

    bool invertRobot)

{

    return gripperInBase(pose, eulerType, invertRobot);

}



bool RobotHandEyeCoordAlign::cameraToWorkpiece(

    const RobotHandEyeCalibrationData& data,

    const Pose6d& flangePose,

    const RobotTransform3d& flangeToWorkpiece,

    RobotTransform3d& workpieceFromCamera,

    QString* errorMessage)

{

    workpieceFromCamera = RobotTransform3d::identity();

    if (!data.loaded)

    {

        if (errorMessage)

        {

            *errorMessage = QStringLiteral("未加载手眼标定结果");

        }

        return false;

    }



    if (data.calibrationType != CalibrationType::EyeToHand)

    {

        if (errorMessage)

        {

            *errorMessage = QStringLiteral("点云合并仅支持眼在手外（相机固定、工件在末端）");

        }

        return false;

    }



    if (!data.hasPoseConvention)

    {

        if (errorMessage)

        {

            *errorMessage = QStringLiteral(

                "标定结果缺少欧拉角与位姿逆约定，无法解释末端坐标。请重新做眼在手外标定。");

        }

        return false;

    }



    const RobotTransform3d baseFromCamera = storedTransformMm(data.storedTransform);

    const RobotTransform3d baseFromFlange = gripperInBaseMm(

        flangePose,

        data.solvedEulerType,

        data.invertRobotPose);

    const RobotTransform3d flangeFromCamera = baseFromFlange.inverse().multiply(baseFromCamera);

    workpieceFromCamera = flangeToWorkpiece.inverse().multiply(flangeFromCamera);

    return true;

}

