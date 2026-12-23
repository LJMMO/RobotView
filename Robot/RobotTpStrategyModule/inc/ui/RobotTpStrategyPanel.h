#ifndef _ROBOTTPSTRATEGYMODULE_PANEL_H_

#define _ROBOTTPSTRATEGYMODULE_PANEL_H_

#include "RobotExport.h"



#include "planning/RobotTpStrategyProcessCatalog.h"

#include "planning/RobotTpStrategyRuntime.h"

#include "planning/RobotTpStrategyTypes.h"



#include <QJsonObject>

#include <QWidget>



#include <functional>

#include <vector>



class QComboBox;

class QLabel;

class QPushButton;

class QTableWidget;

class QToolButton;

class RobotDataManager;

class RobotTpStrategyPropertyPanel;



/// 仿 JLZNPolishWidgetPathPlaning 的轨迹策略规划面板。

class ROBOTTPSTRATEGYMODULE_API RobotTpStrategyPanel : public QWidget

{

    Q_OBJECT



public:

    struct PickedFeature

    {

        QString dataObjectId;

        QString modelDisplayName;

        RobotTpFeatureKind kind = RobotTpFeatureKind::Edge;

        int featureIndex = 1;

    };



    explicit RobotTpStrategyPanel(QWidget* parent = nullptr);



    void setDataManager(RobotDataManager* manager);

    void setPlanningEnvironment(const RobotTpStrategyEnvironment& environment);

    void setPlanningEnvironmentRefresh(std::function<void()> refresh);

    void reloadProcessCatalog();

    void applyCadFeaturePickResult(const QString& modelId, int pickKind, int featureIndex);

    void stopFeatureSelection();

    QJsonObject exportProjectState() const;

    void importProjectState(const QJsonObject& state);

    void clearProjectState();



signals:

    void appendPolishingTrajectoryRequested(

        const std::vector<Pose6d>& approachMm,

        const std::vector<Pose6d>& machiningMm,

        const std::vector<Pose6d>& retractMm);

    void previewPathRequested(

        const std::vector<Pose6d>& posesMm,

        const RobotTpPreviewDisplayOptions& display = {});

    void cadFeaturePickRequested(int pickKind, bool continuous);

    void cadFeaturePickStopRequested();



private slots:

    void onProcessChanged(int index);

    void onStrategyParamsChanged(int nodeIndex, const QJsonObject& params);

    void onRecipeStructureChanged(const RobotTpStrategyProcessRecipe& recipe);

    void onSelectFeaturesButtonToggled(bool checked);

    void onStartSelectFeatures();

    void onStopSelectFeatures();

    void onConfirmClicked();

    void onCancelClicked();

    void onDeleteSelectedFeatures();

    void onDeleteAllFeatures();

    void onSaveParamsClicked();

    void onLoadParamsClicked();

    void onSaveAsParamsClicked();



private:

    void setStatus(const QString& text);

    void refreshPropertyPanel();

    bool reloadCurrentRecipe(QString* errorMessage = nullptr);

    void refreshFeatureTable();

    void updateSelectFeaturesButtonState();

    void appendOrToggleFeature(const PickedFeature& feature);

    /// 仅通过工艺中的「通用预显示策略」生成预显示，不由界面控件开关。

    void runPreview();

    void refreshPlanningEnvironment();

    std::vector<RobotTpStrategySelectedEntity> selectedEntities() const;

    RobotTpFeatureKind pickKindForCurrentProcess() const;

    int cadPickKindForProcess(RobotTpFeatureKind kind) const;

    QString modelDisplayName(const QString& modelId) const;

    QString currentProcessFlowPath() const;

    QString planningFingerprint() const;

    void rememberPlanningResult(const RobotTpStrategyPlanningResult& result);



    RobotDataManager* dataManager_ = nullptr;

    RobotTpStrategyEnvironment environment_;

    std::function<void()> planningEnvironmentRefresh_;

    RobotTpStrategyProcessCatalog catalog_;

    RobotTpStrategyRuntime runtime_;

    RobotTpStrategyProcessRecipe currentRecipe_;

    std::vector<PickedFeature> pickedFeatures_;

    bool selectingFeatures_ = false;

    QPushButton* selectFeaturesButton_ = nullptr;

    QTableWidget* featureTable_ = nullptr;

    QComboBox* processCombo_ = nullptr;

    RobotTpStrategyPropertyPanel* propertyPanel_ = nullptr;

    QToolButton* saveParamsButton_ = nullptr;

    QToolButton* loadParamsButton_ = nullptr;

    QToolButton* saveAsParamsButton_ = nullptr;

    QPushButton* confirmButton_ = nullptr;

    QPushButton* cancelButton_ = nullptr;

    QLabel* statusLabel_ = nullptr;

    QString planningFingerprint_;

    RobotTpStrategyPlanningResult cachedPlanningResult_;

};



#endif // _ROBOTTPSTRATEGYMODULE_PANEL_H_

