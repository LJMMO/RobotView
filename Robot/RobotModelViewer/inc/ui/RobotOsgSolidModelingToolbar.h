#ifndef _ROBOTVIEW_OSG_SOLID_MODELING_TOOLBAR_H_
#define _ROBOTVIEW_OSG_SOLID_MODELING_TOOLBAR_H_
#include "RobotExport.h"

#include <QWidget>
#include <QHBoxLayout>

class ROBOTMODELVIEWER_API RobotOsgSolidModelingToolbar : public QWidget
{
    Q_OBJECT

public:
    explicit RobotOsgSolidModelingToolbar(QWidget* parent = nullptr);

    void applyTheme();
    void setActiveTool(int toolIndex);
    int extrudeDirectionIndex() const;

signals:
    void vertexSketchRequested();
    void lineToolRequested();
    void arcToolRequested();
    void rectangleToolRequested();
    void circleToolRequested();
    void extrudeBossRequested();
    void extrudeCutRequested();
    void applySketchRequested();
    void exitModelingRequested();

private:
    class QToolButton* addTextButton(
        QHBoxLayout* layout,
        const QString& text,
        const QString& tooltip);

    QList<class QToolButton*> sketchToolButtons_;
    class QComboBox* extrudeDirectionCombo_ = nullptr;
    int activeToolIndex_ = 0;
};

#endif // _ROBOTVIEW_OSG_SOLID_MODELING_TOOLBAR_H_
