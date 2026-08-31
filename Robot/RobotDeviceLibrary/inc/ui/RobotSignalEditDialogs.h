#ifndef _ROBOTDEVICELIBRARY_SIGNAL_EDIT_DIALOGS_H_
#define _ROBOTDEVICELIBRARY_SIGNAL_EDIT_DIALOGS_H_
#include "RobotExport.h"

#include "comm/RobotCommTypes.h"
#include "comm/RobotSignalBindingEngine.h"

#include <QVariant>
#include <QWidget>

class ROBOTDEVICELIBRARY_API RobotSignalEditDialogs
{
public:
    struct VirtualSignalEditResult
    {
        RobotVirtualSignal signal;
        QVariant value;
        bool valueChanged = false;
    };

    static bool editCommSession(RobotCommSession* session, QWidget* parent);
    static bool editPhysicalEndpoint(
        RobotPhysicalEndpoint* endpoint,
        const QStringList& sessionNames,
        const QStringList& sessionIds,
        RobotSignalBindingEngine* engine,
        QWidget* parent);
    static bool editVirtualSignal(
        VirtualSignalEditResult* result,
        const RobotVirtualSignal& signal,
        const QVariant& currentValue,
        const QStringList& armIds,
        const QStringList& armNames,
        const RobotSignalGraph& graph,
        RobotSignalBindingEngine* engine,
        QWidget* parent);
    static bool editSignalBinding(
        RobotSignalBinding* binding,
        const RobotSignalGraph& graph,
        QWidget* parent);
};

#endif // _ROBOTDEVICELIBRARY_SIGNAL_EDIT_DIALOGS_H_
