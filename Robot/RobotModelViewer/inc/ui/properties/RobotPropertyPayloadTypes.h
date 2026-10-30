#ifndef _ROBOTVIEW_PROPERTY_PAYLOAD_TYPES_H_
#define _ROBOTVIEW_PROPERTY_PAYLOAD_TYPES_H_

// 跨模块共享的载荷结构已下沉到前端基础库，供设备库等功能模块直接构造并发布到消息总线。
// 本头文件只保留依赖 OSG 视口的载荷，并转接共享定义以维持既有 include 不变。
#include "ui/properties/RobotSharedPropertyPayloadTypes.h"

#include "ui/osg/RobotOsgModelInfo.h"

#include <QMetaType>

struct RobotOsgModelPreviewData
{
    enum class Kind
    {
        Position = 0,
        Rotation = 1
    };

    Kind kind = Kind::Position;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};
Q_DECLARE_METATYPE(RobotOsgModelPreviewData)

#endif
