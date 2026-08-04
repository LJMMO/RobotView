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

signals:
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
    void modelOperationRequested();
    void solidModelingRequested();

private:
};

#endif // _ROBOTVIEW_OSG_VIEW_TOOLBAR_H_
