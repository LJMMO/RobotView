#ifndef _ROBOTVIEW_OSG_VIEW_TOOLBAR_H_
#define _ROBOTVIEW_OSG_VIEW_TOOLBAR_H_
#include "RobotExport.h"

#include <QWidget>

class QToolButton;

class ROBOTMODELVIEWER_API RobotOsgViewToolbar : public QWidget
{
    Q_OBJECT

public:
    explicit RobotOsgViewToolbar(QWidget* parent = nullptr);

    void applyTheme();

    void setUndoEnabled(bool enabled);
    void setRedoEnabled(bool enabled);
    void setUndoToolTip(const QString& text);
    void setRedoToolTip(const QString& text);

signals:
    void undoRequested();
    void redoRequested();
    void viewFrontRequested();
    void viewBackRequested();
    void viewLeftRequested();
    void viewRightRequested();
    void viewTopRequested();
    void viewBottomRequested();
    void viewIsoFrontRightRequested();
    void viewIsoBackLeftRequested();
    void zoomInRequested();
    void zoomOutRequested();
    void frameContentRequested();
    void renderRequested();

private:
    QToolButton* undoButton_ = nullptr;
    QToolButton* redoButton_ = nullptr;
};

#endif // _ROBOTVIEW_OSG_VIEW_TOOLBAR_H_
