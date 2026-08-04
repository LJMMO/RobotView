#ifndef _ROBOTVIEW_OSG_BODY_FRAME_COMPASS_FACTORY_H_
#define _ROBOTVIEW_OSG_BODY_FRAME_COMPASS_FACTORY_H_
#include "RobotExport.h"

#include <osg/BoundingBox>
#include <osg/Group>
#include <osg/Node>
#include <osg/ref_ptr>

// 物体附着罗盘（本体坐标系 / 世界空间）：
// - 仅在模型选中时挂载显示，点击空白取消选中后移除
// - 作为模型或机械臂子节点，跟随本体平移与旋转
// - 平移轴 / 旋转环：X 红、Y 绿、Z 蓝
// - 最高显示层级：Depth::ALWAYS + 高 RenderBin，不被场景物体遮挡
// - 轴与旋转环可拾取，供场景交互拖拽

constexpr const char* kRobotBodyFrameCompassNodeName = "RobotBodyFrameCompass";
constexpr const char* kRobotBodyFrameCompassAxisXName = "RobotBodyFrameCompassAxisX";
constexpr const char* kRobotBodyFrameCompassAxisYName = "RobotBodyFrameCompassAxisY";
constexpr const char* kRobotBodyFrameCompassAxisZName = "RobotBodyFrameCompassAxisZ";
constexpr const char* kRobotBodyFrameCompassRingXName = "RobotBodyFrameCompassRingX";
constexpr const char* kRobotBodyFrameCompassRingYName = "RobotBodyFrameCompassRingY";
constexpr const char* kRobotBodyFrameCompassRingZName = "RobotBodyFrameCompassRingZ";

/// 末端执行器专用罗盘（与本体罗盘同几何，独立命名以免拾取冲突）。
constexpr const char* kRobotEeCompassNodeName = "RobotEeCompass";
constexpr const char* kRobotEeCompassAxisXName = "RobotEeCompassAxisX";
constexpr const char* kRobotEeCompassAxisYName = "RobotEeCompassAxisY";
constexpr const char* kRobotEeCompassAxisZName = "RobotEeCompassAxisZ";
constexpr const char* kRobotEeCompassRingXName = "RobotEeCompassRingX";
constexpr const char* kRobotEeCompassRingYName = "RobotEeCompassRingY";
constexpr const char* kRobotEeCompassRingZName = "RobotEeCompassRingZ";

enum class RobotBodyFrameCompassPart
{
    None = 0,
    AxisX,
    AxisY,
    AxisZ,
    RingX,
    RingY,
    RingZ
};

float robotBodyFrameCompassAxisLengthFromBounds(const osg::BoundingBox& bounds);
osg::ref_ptr<osg::Group> createBodyFrameCompass(float axisLengthMm);
/// 末端执行器罗盘：中心球偏琥珀色，便于与本体罗盘区分。
osg::ref_ptr<osg::Group> createEndEffectorCompass(float axisLengthMm);
void attachBodyFrameCompass(osg::Group* parent, float axisLengthMm);
void detachBodyFrameCompass(osg::Group* parent);
osg::Group* findBodyFrameCompass(osg::Group* parent);
RobotBodyFrameCompassPart robotBodyFrameCompassPartFromNodePath(const osg::NodePath& nodePath);
RobotBodyFrameCompassPart robotEeCompassPartFromNodePath(const osg::NodePath& nodePath);
bool isBodyFrameCompassNode(const osg::Node* node);
bool isEndEffectorCompassNode(const osg::Node* node);
bool isBodyFrameCompassRotationPart(RobotBodyFrameCompassPart part);
int bodyFrameCompassRotationAxisIndex(RobotBodyFrameCompassPart part);

#endif // _ROBOTVIEW_OSG_BODY_FRAME_COMPASS_FACTORY_H_
