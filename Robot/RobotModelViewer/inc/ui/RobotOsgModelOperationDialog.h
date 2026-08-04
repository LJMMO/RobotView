#ifndef _ROBOTVIEW_OSG_MODEL_OPERATION_DIALOG_H_
#define _ROBOTVIEW_OSG_MODEL_OPERATION_DIALOG_H_
#include "RobotExport.h"

#include "ui/osg/RobotOsgFillDirectionMode.h"
#include "ui/osg/RobotOsgModelEditTool.h"
#include "ui/osg/RobotOsgModelInfo.h"

#include <QDialog>
#include <QList>
#include <QHideEvent>
#include <QShowEvent>

class QComboBox;
class QDoubleSpinBox;
class QGroupBox;
class QLabel;
class QPushButton;
class QRadioButton;

class ROBOTMODELVIEWER_API RobotOsgModelOperationDialog : public QDialog
{
    Q_OBJECT

public:
    explicit RobotOsgModelOperationDialog(QWidget* parent = nullptr);

    void setSceneModels(const QList<RobotOsgModelInfo>& models);

    QString selectedModelId() const;
    double radius() const;
    double depth() const;
    RobotOsgModelEditTool selectedToolType() const;
    RobotOsgFillDirectionMode selectedFillDirectionMode() const;
    bool isLongPressMode() const;

public slots:
    void setStatusText(const QString& text);
    void setCutBusy(bool busy);

signals:
    void operationModeActiveChanged(bool active);
    void operationConfigChanged();
    void exportStepRequested(const QString& modelId);
    void exportStlRequested(const QString& modelId);
    void restoreImportRequested(const QString& modelId);
    void clearVisualHolesRequested(const QString& modelId);

protected:
    void showEvent(QShowEvent* event) override;
    void hideEvent(QHideEvent* event) override;

private slots:
    void onModelChanged();
    void onParameterChanged();
    void onModeChanged();
    void onToolChanged();
    void onFillDirectionChanged();
    void onExportStep();
    void onExportStl();
    void onRestoreImport();
    void onClearVisualHoles();

private:
    void setupUi();
    void refreshModelList();
    void refreshParameterDefaults();
    void updateParameterLabels();
    void updateFillDirectionVisibility();
    void updateSpecialToolVisibility();
    RobotOsgModelInfo selectedModelInfo() const;
    bool isModelEligibleForCurrentTool(const RobotOsgModelInfo& model) const;
    void updateEditableState();

    QList<RobotOsgModelInfo> models_;
    QComboBox* modelCombo_ = nullptr;
    QRadioButton* circularToolRadio_ = nullptr;
    QRadioButton* fillToolRadio_ = nullptr;
    QRadioButton* boxToolRadio_ = nullptr;
    QRadioButton* visualHoleToolRadio_ = nullptr;
    QRadioButton* clickModeRadio_ = nullptr;
    QRadioButton* longPressModeRadio_ = nullptr;
    QGroupBox* fillDirectionGroup_ = nullptr;
    QComboBox* fillDirectionCombo_ = nullptr;
    QDoubleSpinBox* radiusSpin_ = nullptr;
    QDoubleSpinBox* depthSpin_ = nullptr;
    QLabel* primaryParamLabel_ = nullptr;
    QPushButton* exportStepButton_ = nullptr;
    QPushButton* exportStlButton_ = nullptr;
    QPushButton* restoreImportButton_ = nullptr;
    QPushButton* clearVisualHolesButton_ = nullptr;
    QLabel* statusLabel_ = nullptr;
    bool suppressParameterSignals_ = false;
};

#endif // _ROBOTVIEW_OSG_MODEL_OPERATION_DIALOG_H_
