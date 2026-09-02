#ifndef _ROBOTVIEW_PAYLOAD_CODEC_REGISTRATION_H_
#define _ROBOTVIEW_PAYLOAD_CODEC_REGISTRATION_H_

/// 登记全部总线载荷的 JSON 编解码器。
///
/// 编解码机制在 RobotBackend，类型目录必须落在能同时看到通信类型、运动学类型、
/// 属性页 DTO 与视口类型的层，也就是外壳。启动时调用一次即可，重复调用安全。
void robotRegisterPayloadCodecs();

#endif
