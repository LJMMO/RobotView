#ifndef _ROBOTMODELVIEWER_OSG_ARTICULATED_ARM_BUILDER_H_
#define _ROBOTMODELVIEWER_OSG_ARTICULATED_ARM_BUILDER_H_
#include "RobotExport.h"

#include "core/RobotTransform3d.h"
#include "kinematics/RobotUrdfJoint.h"

#include <osg/Matrix>
#include <osg/ref_ptr>
#include <vector>

namespace osg
{
class Group;
class MatrixTransform;
}

class ROBOTMODELVIEWER_API RobotArmDevice;

struct ROBOTMODELVIEWER_API RobotOsgArticulatedArmHandles
{
    // 场景根（已是 mm 坐标系，与 OSG 视口一致）
    osg::ref_ptr<osg::MatrixTransform> displayRoot;
    osg::ref_ptr<osg::Group> root;
    // URDF link 坐标系 motion（子关节挂载点 + FK 一致）
    std::vector<osg::ref_ptr<osg::MatrixTransform>> linkTransforms;
    bool usesUrdfJointTree = false;
};

class ROBOTMODELVIEWER_API RobotOsgArticulatedArmBuilder
{
public:
    static RobotOsgArticulatedArmHandles build(const RobotArmDevice& arm);
    static RobotOsgArticulatedArmHandles build(
        const RobotArmDevice& arm,
        const std::vector<RobotTransform3d>& linkTransforms);

    static void updateLinkTransforms(
        const RobotOsgArticulatedArmHandles& handles,
        const std::vector<RobotTransform3d>& linkTransforms);
    static void updateLinkTransforms(
        const RobotOsgArticulatedArmHandles& handles,
        const RobotArmDevice& arm);

    static osg::Matrix toOsgMatrix(const RobotTransform3d& transform);

    // URDF/运动学 SI 米 → OSG 场景 mm（仅缩放平移，旋转不变）
    static osg::Matrix toOsgMatrixSceneMm(const RobotTransform3d& transformInMeters);

    static osg::Matrix toOsgJointMotionMatrix(const RobotUrdfJoint& joint, double jointValue);

    static osg::Matrix toOsgJointTotalMatrix(const RobotUrdfJoint& joint, double jointValue);
};

#endif // _ROBOTMODELVIEWER_OSG_ARTICULATED_ARM_BUILDER_H_
