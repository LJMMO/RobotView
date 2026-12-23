#ifndef _ROBOTTPSTRATEGYMODULE_MODULE_H_

#define _ROBOTTPSTRATEGYMODULE_MODULE_H_

#include "RobotExport.h"



#include "core/RobotTypes.h"

#include "planning/RobotTpStrategyTypes.h"

#include "ui/RobotWorkspaceModule.h"



#include <QPointer>

#include <QWidget>



#include <functional>

#include <vector>



class ROBOTBACKEND_API RobotDataManager;

class RobotTpStrategyPanel;



class ROBOTTPSTRATEGYMODULE_API RobotTpStrategyModule : public QWidget, public RobotWorkspaceModule

{

    Q_OBJECT



public:

    explicit RobotTpStrategyModule(QWidget* parent = nullptr);



    QString moduleId() const override;

    QString title() const override;

    QWidget* centralWidget() override;

    QList<DockSpec> docks() const override;

    void setDataManager(RobotDataManager* manager) override;

    void setMessageBus(RobotMessageBus* bus) override;

    void setPlanningEnvironment(const RobotTpStrategyEnvironment& environment);

    void setPlanningEnvironmentRefresh(std::function<void()> refresh);

    void activate() override;

    void deactivate() override;

    void onDockDeactivated(const QString& dockId) override;

    void stopFeatureSelection();

    bool saveToProject(RobotJunProjectWriter& writer, QString& errorMessage) override;

    bool loadFromProject(RobotJunProjectReader& reader, QString& errorMessage) override;

    void resetProjectData() override;



public slots:

    void onCadFeatureEdgePicked(const QString& modelId, int edgeIndex);

    void onCadFeatureFacePicked(const QString& modelId, int faceIndex);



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



private:

    RobotDataManager* dataManager_ = nullptr;

    QPointer<QWidget> centralPlaceholder_;

    QPointer<QWidget> dockRoot_;

    QPointer<RobotTpStrategyPanel> panel_;

};



#endif // _ROBOTTPSTRATEGYMODULE_MODULE_H_

