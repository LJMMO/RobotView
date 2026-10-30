#ifndef _ROBOTMODELVIEWER_OSG_PROGRAM_TOOLBAR_H_
#define _ROBOTMODELVIEWER_OSG_PROGRAM_TOOLBAR_H_
#include "RobotExport.h"

#include <QWidget>

class ROBOTMODELVIEWER_API RobotOsgProgramToolbar : public QWidget
{
    Q_OBJECT

public:
    explicit RobotOsgProgramToolbar(QWidget* parent = nullptr);

    void applyTheme();
    void setPlaybackEnabled(bool enabled);
    double playbackSpeed() const;

signals:
    void playRequested();
    void pauseRequested();
    void stopRequested();
    void playbackSpeedChanged(double speed);

private:
    class QToolButton* playButton_ = nullptr;
    class QToolButton* pauseButton_ = nullptr;
    class QToolButton* stopButton_ = nullptr;
    class QComboBox* speedCombo_ = nullptr;
};

#endif // _ROBOTMODELVIEWER_OSG_PROGRAM_TOOLBAR_H_
