#ifndef _ROBOTVIEW_PROPERTY_FORM_UTILS_H_
#define _ROBOTVIEW_PROPERTY_FORM_UTILS_H_
#include "RobotExport.h"

#include <QString>

class QDoubleSpinBox;
class QLabel;
class QWidget;

namespace RobotPropertyFormUtils
{
ROBOTMODELVIEWER_API QLabel* createFieldLabel(const QString& text, QWidget* parent);
ROBOTMODELVIEWER_API QLabel* createValueLabel(QWidget* parent);
ROBOTMODELVIEWER_API void applyPropertyTextColors(QWidget* root);
ROBOTMODELVIEWER_API QDoubleSpinBox* createPositionSpin(QWidget* parent);
ROBOTMODELVIEWER_API QDoubleSpinBox* createRotationSpin(QWidget* parent);
ROBOTMODELVIEWER_API void setFieldValue(QLabel* valueLabel, const QString& text);
ROBOTMODELVIEWER_API void setCountFieldValue(QLabel* valueLabel, int count);
} // namespace RobotPropertyFormUtils

#endif // _ROBOTVIEW_PROPERTY_FORM_UTILS_H_
