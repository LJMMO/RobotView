#ifndef _ROBOTCAMERACALIBRATION_HAND_EYE_COORD_ALIGN_H_
#define _ROBOTCAMERACALIBRATION_HAND_EYE_COORD_ALIGN_H_
#include "RobotExport.h"

#include "core/RobotTransform3d.h"
#include "core/RobotTypes.h"

#include <QString>

struct ROBOTCAMERACALIBRATION_API RobotHandEyeCalibrationData
{
    bool loaded = false;
    CalibrationType calibrationType = CalibrationType::EyeInHand;
    RobotTransform3d storedTransform = RobotTransform3d::identity();
    QString sourcePath;
    QString message;
    /// 旧标定 JSON 没有这两项时为 false。眼在手外点云融合必须拒绝这种结果。
    bool hasPoseConvention = false;
    RobotEulerType solvedEulerType = RobotEulerType::FixedRxRyRz;
    bool invertRobotPose = false;
};

class ROBOTCAMERACALIBRATION_API RobotHandEyeCoordAlign
{
public:
    static bool loadLatest(RobotHandEyeCalibrationData& data, QString* errorMessage = nullptr);
    static bool loadFromFile(
        const QString& filePath,
        RobotHandEyeCalibrationData& data,
        QString* errorMessage = nullptr);

    // 标定矩阵平移单位为 mm，与机械臂位姿、点云一致。
    static RobotTransform3d storedTransformMm(const RobotTransform3d& storedTransform);

    // 相机(OpenCV) -> 机器人基座，平移为 mm。
    static RobotTransform3d cameraToRobotBase(
        const RobotHandEyeCalibrationData& data,
        const RobotTransform3d& gripperInBaseMm);

    // 将机械臂基座放置到与相机系点云对齐的世界位姿：T_world_base。
    static RobotTransform3d baseTransformForCameraAlignedScene(
        const RobotHandEyeCalibrationData& data,
        const RobotTransform3d& gripperInBaseMm);

    // OpenCV 相机系 -> OSG 显示系（Y 轴翻转）。
    static RobotTransform3d openCvCameraToOsgDisplay();

    /// 与手眼求解相同：Pose6d 平移为毫米、姿态为度，得到 T_base_flange（毫米）。
    static RobotTransform3d gripperInBase(
        const Pose6d& pose,
        RobotEulerType eulerType,
        bool invertRobot);

    /// 与 gripperInBase 相同，平移为毫米。
    static RobotTransform3d gripperInBaseMm(
        const Pose6d& pose,
        RobotEulerType eulerType,
        bool invertRobot);

    /// 眼在手外：P_workpiece = T_workpiece_cam * P_cam（毫米）。
    /// flangeToWorkpiece 为 T_flange_workpiece，默认单位阵（末端系即工件系）。
    static bool cameraToWorkpiece(
        const RobotHandEyeCalibrationData& data,
        const Pose6d& flangePose,
        const RobotTransform3d& flangeToWorkpiece,
        RobotTransform3d& workpieceFromCamera,
        QString* errorMessage = nullptr);
};

#endif // _ROBOTCAMERACALIBRATION_HAND_EYE_COORD_ALIGN_H_
