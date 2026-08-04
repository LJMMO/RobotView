#include "ui/RobotOsgSketchEditorWidget.h"

#include <QEvent>
#include <QGraphicsEllipseItem>
#include <QGraphicsLineItem>
#include <QGraphicsRectItem>
#include <QGraphicsScene>
#include <QGraphicsView>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QVBoxLayout>

#include <cmath>

RobotOsgSketchEditorWidget::RobotOsgSketchEditorWidget(QWidget* parent)
    : QWidget(parent)
{
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);

    scene_ = new QGraphicsScene(this);
    scene_->setSceneRect(-200.0, -200.0, 400.0, 400.0);

    view_ = new QGraphicsView(scene_, this);
    view_->setRenderHint(QPainter::Antialiasing, true);
    view_->setDragMode(QGraphicsView::RubberBandDrag);
    view_->viewport()->installEventFilter(this);
    view_->setFocusPolicy(Qt::StrongFocus);
    layout->addWidget(view_);
}

void RobotOsgSketchEditorWidget::setTool(Tool tool)
{
    tool_ = tool;
}

void RobotOsgSketchEditorWidget::clearSketch()
{
    scene_->clear();
    previewItem_ = nullptr;
    drawing_ = false;
}

void RobotOsgSketchEditorWidget::loadFromSketchEntities(
    const QList<QPair<QPointF, QPointF>>& lines,
    const QList<QPair<QPointF, QPointF>>& rectangles,
    const QList<QPair<QPointF, double>>& circles)
{
    clearSketch();
    for (const auto& line : lines)
    {
        scene_->addLine(line.first.x(), line.first.y(), line.second.x(), line.second.y());
    }
    for (const auto& rect : rectangles)
    {
        scene_->addRect(QRectF(rect.first, rect.second).normalized());
    }
    for (const auto& circle : circles)
    {
        const double radius = circle.second;
        scene_->addEllipse(
            circle.first.x() - radius,
            circle.first.y() - radius,
            radius * 2.0,
            radius * 2.0);
    }
}

QList<QPair<QPointF, QPointF>> RobotOsgSketchEditorWidget::lines() const
{
    QList<QPair<QPointF, QPointF>> result;
    for (QGraphicsItem* item : scene_->items())
    {
        if (auto* line = dynamic_cast<QGraphicsLineItem*>(item))
        {
            result.append({line->line().p1(), line->line().p2()});
        }
    }
    return result;
}

QList<QPair<QPointF, double>> RobotOsgSketchEditorWidget::circles() const
{
    QList<QPair<QPointF, double>> result;
    for (QGraphicsItem* item : scene_->items())
    {
        if (auto* ellipse = dynamic_cast<QGraphicsEllipseItem*>(item))
        {
            const QRectF rect = ellipse->rect();
            if (std::abs(rect.width() - rect.height()) > 1.0e-3)
            {
                continue;
            }
            result.append({rect.center(), rect.width() * 0.5});
        }
    }
    return result;
}

QList<QPair<QPointF, QPointF>> RobotOsgSketchEditorWidget::rectangles() const
{
    QList<QPair<QPointF, QPointF>> result;
    for (QGraphicsItem* item : scene_->items())
    {
        if (auto* rectItem = dynamic_cast<QGraphicsRectItem*>(item))
        {
            const QRectF rect = rectItem->rect();
            result.append({rect.topLeft(), rect.bottomRight()});
        }
    }
    return result;
}

bool RobotOsgSketchEditorWidget::eventFilter(QObject* watched, QEvent* event)
{
    if (watched == view_->viewport())
    {
        if (event->type() == QEvent::KeyPress || event->type() == QEvent::KeyRelease)
        {
            auto* keyEvent = static_cast<QKeyEvent*>(event);
            snapHorizontalVertical_ = keyEvent->modifiers().testFlag(Qt::ShiftModifier);
        }
    }

    if (watched != view_->viewport() || tool_ == Tool::Select)
    {
        return QWidget::eventFilter(watched, event);
    }

    if (event->type() == QEvent::MouseButtonPress)
    {
        auto* mouseEvent = static_cast<QMouseEvent*>(event);
        if (mouseEvent->button() != Qt::LeftButton)
        {
            return false;
        }

        snapHorizontalVertical_ = mouseEvent->modifiers().testFlag(Qt::ShiftModifier);
        startPoint_ = view_->mapToScene(mouseEvent->pos());
        drawing_ = true;

        if (tool_ == Tool::Line)
        {
            previewItem_ = scene_->addLine(startPoint_.x(), startPoint_.y(), startPoint_.x(), startPoint_.y());
        }
        else if (tool_ == Tool::Rectangle)
        {
            previewItem_ = scene_->addRect(startPoint_.x(), startPoint_.y(), 0.0, 0.0);
        }
        else if (tool_ == Tool::Circle)
        {
            previewItem_ = scene_->addEllipse(startPoint_.x(), startPoint_.y(), 0.0, 0.0);
        }
        return true;
    }

    if (event->type() == QEvent::MouseMove && drawing_)
    {
        auto* mouseEvent = static_cast<QMouseEvent*>(event);
        QPointF current = view_->mapToScene(mouseEvent->pos());
        snapHorizontalVertical_ = mouseEvent->modifiers().testFlag(Qt::ShiftModifier);

        if (tool_ == Tool::Line && snapHorizontalVertical_)
        {
            const double dx = std::abs(current.x() - startPoint_.x());
            const double dy = std::abs(current.y() - startPoint_.y());
            if (dx >= dy)
            {
                current.setY(startPoint_.y());
            }
            else
            {
                current.setX(startPoint_.x());
            }
        }

        if (auto* line = dynamic_cast<QGraphicsLineItem*>(previewItem_))
        {
            line->setLine(startPoint_.x(), startPoint_.y(), current.x(), current.y());
        }
        else if (auto* rect = dynamic_cast<QGraphicsRectItem*>(previewItem_))
        {
            rect->setRect(QRectF(startPoint_, current).normalized());
        }
        else if (auto* ellipse = dynamic_cast<QGraphicsEllipseItem*>(previewItem_))
        {
            const double radius = std::hypot(current.x() - startPoint_.x(), current.y() - startPoint_.y());
            ellipse->setRect(
                startPoint_.x() - radius,
                startPoint_.y() - radius,
                radius * 2.0,
                radius * 2.0);
        }
        return true;
    }

    if (event->type() == QEvent::MouseButtonRelease && drawing_)
    {
        finishCurrentItem();
        Q_EMIT sketchChanged();
        return true;
    }

    return QWidget::eventFilter(watched, event);
}

void RobotOsgSketchEditorWidget::finishCurrentItem()
{
    drawing_ = false;
    previewItem_ = nullptr;
}
