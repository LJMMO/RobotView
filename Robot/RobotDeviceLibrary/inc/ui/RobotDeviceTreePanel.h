#ifndef _ROBOTDEVICELIBRARY_DEVICE_TREE_PANEL_H_
#define _ROBOTDEVICELIBRARY_DEVICE_TREE_PANEL_H_
#include "RobotExport.h"

#include <QWidget>

class QScrollArea;
class QPushButton;
class QLabel;
class QVBoxLayout;

class ROBOTDEVICELIBRARY_API RobotDeviceTreePanel : public QWidget
{
    Q_OBJECT

public:
    explicit RobotDeviceTreePanel(QWidget* parent = nullptr);

    void refreshCatalog();

signals:
    void catalogImportRequested(const QString& urdfPath);
    void importArmRequested();

private slots:
    void onCatalogEntryClicked();

private:
    void rebuildCatalogUi();
    QWidget* createCatalogEntryWidget(
        const QString& urdfPath,
        const QString& thumbnailPath,
        const QString& modelName);

    QScrollArea* catalogScroll_ = nullptr;
    QWidget* catalogContent_ = nullptr;
    QVBoxLayout* catalogLayout_ = nullptr;
    QPushButton* importUrdfButton_ = nullptr;
    QLabel* hintLabel_ = nullptr;
};

#endif // _ROBOTDEVICELIBRARY_DEVICE_TREE_PANEL_H_
