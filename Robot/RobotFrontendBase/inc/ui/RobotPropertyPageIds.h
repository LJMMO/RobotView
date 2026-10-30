#ifndef _ROBOTFRONTENDBASE_PROPERTY_PAGE_IDS_H_
#define _ROBOTFRONTENDBASE_PROPERTY_PAGE_IDS_H_

#include <QString>

namespace RobotPropertyPageIds
{
inline const QString Empty = QStringLiteral("empty");
inline const QString CadModel = QStringLiteral("cadModel");
inline const QString PoseWaypoint = QStringLiteral("poseWaypoint");
inline const QString FloorGrid = QStringLiteral("floorGrid");
inline const QString LogicInstruction = QStringLiteral("logicInstruction");
inline const QString FrameInstruction = QStringLiteral("frameInstruction");
inline const QString ArmBasic = QStringLiteral("armBasic");
inline const QString ArmFrame = QStringLiteral("armFrame");
inline const QString CallInstruction = QStringLiteral("callInstruction");
inline const QString CommSession = QStringLiteral("commSession");
inline const QString PhysicalEndpoint = QStringLiteral("physicalEndpoint");
inline const QString SignalBinding = QStringLiteral("signalBinding");
inline const QString VirtualSignal = QStringLiteral("virtualSignal");
inline const QString Viewport = QStringLiteral("viewport");
} // namespace RobotPropertyPageIds

#endif
