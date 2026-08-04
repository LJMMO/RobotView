#ifndef _ROBOTVIEW_OSG_SKETCH_EDITOR_WIDGET_H_
#define _ROBOTVIEW_OSG_SKETCH_EDITOR_WIDGET_H_
#include "RobotExport.h"

#include <QWidget>

class QGraphicsScene;
class QGraphicsView;

class ROBOTMODELVIEWER_API RobotOsgSketchEditorWidget : public QWidget
{
    Q_OBJECT

public:
    enum class Tool
    {
        Select = 0,
        Line,
        Rectangle,
        Circle
    };

    explicit RobotOsgSketchEditorWidget(QWidget* parent = nullptr);

    void setTool(Tool tool);
    void clearSketch();
    void loadFromSketchEntities(
        const QList<QPair<QPointF, QPointF>>& lines,
        const QList<QPair<QPointF, QPointF>>& rectangles,
        const QList<QPair<QPointF, double>>& circles);

    QList<QPair<QPointF, QPointF>> lines() const;
    QList<QPair<QPointF, double>> circles() const;
    QList<QPair<QPointF, QPointF>> rectangles() const;

    void setSnapHorizontalVertical(bool enabled) { snapHorizontalVertical_ = enabled; }

signals:
    void sketchChanged();

protected:
    bool eventFilter(QObject* watched, QEvent* event) override;

private:
    void finishCurrentItem();

    QGraphicsView* view_ = nullptr;
    QGraphicsScene* scene_ = nullptr;
    Tool tool_ = Tool::Line;
    bool drawing_ = false;
    QPointF startPoint_;
    class QGraphicsItem* previewItem_ = nullptr;
    bool snapHorizontalVertical_ = false;
};

#endif // _ROBOTVIEW_OSG_SKETCH_EDITOR_WIDGET_H_
