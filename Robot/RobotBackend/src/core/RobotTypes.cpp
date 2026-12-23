#include "core/RobotTypes.h"

QString calibrationTypeToString(CalibrationType type)
{
    switch (type)
    {
    case CalibrationType::EyeInHand:
        return QStringLiteral("眼在手上");
    case CalibrationType::EyeToHand:
        return QStringLiteral("眼在手外");
    }

    return QStringLiteral("未知");
}

CalibrationType calibrationTypeFromString(const QString& text)
{
    if (text.contains(QStringLiteral("眼在手外"))
        || text.contains(QStringLiteral("Eye-to-Hand"), Qt::CaseInsensitive)
        || text.contains(QStringLiteral("EyeToHand"), Qt::CaseInsensitive)
        || text.contains(QStringLiteral("eye_to_hand"), Qt::CaseInsensitive))
    {
        return CalibrationType::EyeToHand;
    }

    return CalibrationType::EyeInHand;
}

QString robotEulerTypeToString(RobotEulerType type)
{
    switch (type)
    {
    case RobotEulerType::FixedRxRyRz:
        return QStringLiteral("Fixed_RX_RY_RZ");
    case RobotEulerType::DynamicRxRyRz:
        return QStringLiteral("Dynamic_RX_RY_RZ");
    case RobotEulerType::FixedRxRzRy:
        return QStringLiteral("Fixed_RX_RZ_RY");
    case RobotEulerType::DynamicRxRzRy:
        return QStringLiteral("Dynamic_RX_RZ_RY");
    case RobotEulerType::FixedRyRxRz:
        return QStringLiteral("Fixed_RY_RX_RZ");
    case RobotEulerType::DynamicRyRxRz:
        return QStringLiteral("Dynamic_RY_RX_RZ");
    case RobotEulerType::FixedRyRzRx:
        return QStringLiteral("Fixed_RY_RZ_RX");
    case RobotEulerType::DynamicRyRzRx:
        return QStringLiteral("Dynamic_RY_RZ_RX");
    case RobotEulerType::FixedRzRxRy:
        return QStringLiteral("Fixed_RZ_RX_RY");
    case RobotEulerType::DynamicRzRxRy:
        return QStringLiteral("Dynamic_RZ_RX_RY");
    case RobotEulerType::FixedRzRyRx:
        return QStringLiteral("Fixed_RZ_RY_RX");
    case RobotEulerType::DynamicRzRyRx:
        return QStringLiteral("Dynamic_RZ_RY_RX");
    case RobotEulerType::RotationVector:
        return QStringLiteral("RotationVector");
    }

    return QStringLiteral("Fixed_RX_RY_RZ");
}

RobotEulerType robotEulerTypeFromString(const QString& text)
{
    if (text == QStringLiteral("Dynamic_RX_RY_RZ"))
    {
        return RobotEulerType::DynamicRxRyRz;
    }
    if (text == QStringLiteral("Fixed_RX_RZ_RY"))
    {
        return RobotEulerType::FixedRxRzRy;
    }
    if (text == QStringLiteral("Dynamic_RX_RZ_RY"))
    {
        return RobotEulerType::DynamicRxRzRy;
    }
    if (text == QStringLiteral("Fixed_RY_RX_RZ"))
    {
        return RobotEulerType::FixedRyRxRz;
    }
    if (text == QStringLiteral("Dynamic_RY_RX_RZ"))
    {
        return RobotEulerType::DynamicRyRxRz;
    }
    if (text == QStringLiteral("Fixed_RY_RZ_RX"))
    {
        return RobotEulerType::FixedRyRzRx;
    }
    if (text == QStringLiteral("Dynamic_RY_RZ_RX"))
    {
        return RobotEulerType::DynamicRyRzRx;
    }
    if (text == QStringLiteral("Fixed_RZ_RX_RY"))
    {
        return RobotEulerType::FixedRzRxRy;
    }
    if (text == QStringLiteral("Dynamic_RZ_RX_RY"))
    {
        return RobotEulerType::DynamicRzRxRy;
    }
    if (text == QStringLiteral("Fixed_RZ_RY_RX"))
    {
        return RobotEulerType::FixedRzRyRx;
    }
    if (text == QStringLiteral("Dynamic_RZ_RY_RX"))
    {
        return RobotEulerType::DynamicRzRyRx;
    }
    if (text == QStringLiteral("RotationVector"))
    {
        return RobotEulerType::RotationVector;
    }
    if (text == QStringLiteral("Fixed_RX_RY_RZ"))
    {
        return RobotEulerType::FixedRxRyRz;
    }

    if (text == QStringLiteral("XYZ_Extrinsic"))
    {
        return RobotEulerType::FixedRxRyRz;
    }
    if (text == QStringLiteral("XZY_Extrinsic"))
    {
        return RobotEulerType::FixedRxRzRy;
    }
    if (text == QStringLiteral("YXZ_Extrinsic"))
    {
        return RobotEulerType::FixedRyRxRz;
    }
    if (text == QStringLiteral("YZX_Extrinsic"))
    {
        return RobotEulerType::FixedRyRzRx;
    }
    if (text == QStringLiteral("ZXY_Extrinsic"))
    {
        return RobotEulerType::FixedRzRxRy;
    }
    if (text == QStringLiteral("ZYX_Extrinsic"))
    {
        return RobotEulerType::FixedRzRyRx;
    }
    if (text == QStringLiteral("ZYX_Intrinsic"))
    {
        return RobotEulerType::DynamicRzRyRx;
    }

    return RobotEulerType::FixedRxRyRz;
}

QString robotEulerTypeDisplayName(RobotEulerType type)
{
    switch (type)
    {
    case RobotEulerType::FixedRxRyRz:
        return QStringLiteral("固定欧拉角 RX RY RZ");
    case RobotEulerType::DynamicRxRyRz:
        return QStringLiteral("动态欧拉角 RX RY RZ");
    case RobotEulerType::FixedRxRzRy:
        return QStringLiteral("固定欧拉角 RX RZ RY");
    case RobotEulerType::DynamicRxRzRy:
        return QStringLiteral("动态欧拉角 RX RZ RY");
    case RobotEulerType::FixedRyRxRz:
        return QStringLiteral("固定欧拉角 RY RX RZ");
    case RobotEulerType::DynamicRyRxRz:
        return QStringLiteral("动态欧拉角 RY RX RZ");
    case RobotEulerType::FixedRyRzRx:
        return QStringLiteral("固定欧拉角 RY RZ RX");
    case RobotEulerType::DynamicRyRzRx:
        return QStringLiteral("动态欧拉角 RY RZ RX");
    case RobotEulerType::FixedRzRxRy:
        return QStringLiteral("固定欧拉角 RZ RX RY");
    case RobotEulerType::DynamicRzRxRy:
        return QStringLiteral("动态欧拉角 RZ RX RY");
    case RobotEulerType::FixedRzRyRx:
        return QStringLiteral("固定欧拉角 RZ RY RX");
    case RobotEulerType::DynamicRzRyRx:
        return QStringLiteral("动态欧拉角 RZ RY RX");
    case RobotEulerType::RotationVector:
        return QStringLiteral("旋转向量");
    }

    return QStringLiteral("固定欧拉角 RX RY RZ");
}
