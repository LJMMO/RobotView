#include "ui/RobotSelectionBroker.h"

RobotSelectionBroker::RobotSelectionBroker(QObject* parent)
    : QObject(parent)
{
}

void RobotSelectionBroker::publish(const RobotPropertySelection& selection)
{
    emit selectionRequested(selection);
}
