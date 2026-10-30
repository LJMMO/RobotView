#ifndef _ROBOTMODELVIEWER_FEATURE_SURFACE_FIT_PANEL_H_

#define _ROBOTMODELVIEWER_FEATURE_SURFACE_FIT_PANEL_H_

#include "RobotExport.h"



#include <QWidget>



class QDoubleSpinBox;

class QLabel;

class QPushButton;

class QTreeWidget;

class RobotDataManager;



/// 左侧「特征曲面拟合」：选中高亮、提取本体邻域、再拟合二次曲面。

class ROBOTMODELVIEWER_API RobotFeatureSurfaceFitPanel : public QWidget

{

    Q_OBJECT



public:

    explicit RobotFeatureSurfaceFitPanel(QWidget* parent = nullptr);



    void setDataManager(RobotDataManager* manager);

    void refreshPointCloudList();

    void setResultText(const QString& text);

    void markExtractReady(bool ready, const QString& featureId = QString(), double distanceMm = -1.0);
    void setOperationBusy(bool busy);



signals:

    void selectionChanged(const QString& cloudModelId);

    void extractRequested(const QString& featureCloudId, double distanceMm);

    void fitRequested(const QString& featureCloudId, double distanceMm);

    void clearRequested();



private slots:

    void onRefreshClicked();

    void onExtractClicked();

    void onFitClicked();

    void onClearClicked();

    void onCloudTreeSelectionChanged();

    void onDistanceChanged();



private:

    struct Selection

    {

        QString modelId;

        bool feature = false;

        bool valid = false;

    };



    Selection currentSelection() const;

    void invalidateExtract();

    void updateActionButtons();

    void setStatus(const QString& text);



    RobotDataManager* dataManager_ = nullptr;

    QTreeWidget* cloudTree_ = nullptr;

    QDoubleSpinBox* distanceSpin_ = nullptr;

    QPushButton* extractButton_ = nullptr;

    QPushButton* fitButton_ = nullptr;

    QLabel* resultLabel_ = nullptr;

    QLabel* statusLabel_ = nullptr;

    QString extractedFeatureId_;

    double extractedDistance_ = -1.0;

    bool extractReady_ = false;
    bool operationBusy_ = false;

};



#endif // _ROBOTMODELVIEWER_FEATURE_SURFACE_FIT_PANEL_H_

