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
};

class ROBOTCAMERACALIBRATION_API RobotHandEyeCoordAlign
{
public:
    static bool loadLatest(RobotHandEyeCalibrationData& data, QString* errorMessage = nullptr);

    // 标定矩阵平移单位为 mm；OSG 视口场景亦为 mm（机械臂运动学内部仍为 m，显示时换算）。
    static RobotTransform3d storedTransformInMeters(const RobotTransform3d& storedTransform);

    // 相机(OpenCV) -> 机器人基座，平移输出为 m。
    static RobotTransform3d cameraToRobotBase(
        const RobotHandEyeCalibrationData& data,
        const RobotTransform3d& gripperInBaseMeters);

    // 将机械臂基座放置到与相机系点云对齐的世界位姿：T_world_base。
    static RobotTransform3d baseTransformForCameraAlignedScene(
        const RobotHandEyeCalibrationData& data,
        const RobotTransform3d& gripperInBaseMeters);

    // OpenCV 相机系 -> OSG 显示系（Y 轴翻转）。
    static RobotTransform3d openCvCameraToOsgDisplay();
};

#endif // _ROBOTCAMERACALIBRATION_HAND_EYE_COORD_ALIGN_H_
