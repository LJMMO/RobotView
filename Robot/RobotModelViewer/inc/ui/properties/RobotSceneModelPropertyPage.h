#ifndef _ROBOTVIEW_SCENE_MODEL_PROPERTY_PAGE_H_
#define _ROBOTVIEW_SCENE_MODEL_PROPERTY_PAGE_H_
#include "RobotExport.h"

#include "ui/osg/RobotOsgModelInfo.h"
#include "ui/properties/RobotPropertyPage.h"
#include "ui/properties/RobotPropertyPayloadTypes.h"

class QDoubleSpinBox;
class QFormLayout;
class QLabel;

class ROBOTMODELVIEWER_API RobotSceneModelPropertyPage : public RobotPropertyPage
{
    Q_OBJECT

public:
    explicit RobotSceneModelPropertyPage(QWidget* parent = nullptr);
    explicit RobotSceneModelPropertyPage(
        const QString& pageId,
        const QString& defaultTitle,
        QWidget* parent = nullptr);

    bool load(const RobotPropertyPayload& payload) override;
    bool refresh(const RobotPropertyPayload& payload) override;
    void clear() override;

protected:
    void finalizeSpecializedUi();
    virtual void appendSpecializedRows(QFormLayout* form) { Q_UNUSED(form); }
    virtual void loadSpecializedFields(const RobotOsgModelInfo& info) { Q_UNUSED(info); }
    virtual void clearSpecializedFields() {}

private slots:
    void onPositionSpinChanged(double value);
    void onRotationSpinChanged(double value);

private:
    void setupCommonUi();
    void loadModelInfo(const RobotOsgModelInfo& info);
    RobotOsgModelInfo currentModelInfo() const;
    void setPositionSpinValues(double x, double y, double z);
    void setRotationSpinValues(double x, double y, double z);
    void emitPreview(RobotOsgModelPreviewData::Kind kind);
    void emitCommitted();

    QFormLayout* form_ = nullptr;
    QLabel* nameValue_ = nullptr;
    QLabel* kindValue_ = nullptr;
    QLabel* sourcePathValue_ = nullptr;
    QDoubleSpinBox* positionXSpin_ = nullptr;
    QDoubleSpinBox* positionYSpin_ = nullptr;
    QDoubleSpinBox* positionZSpin_ = nullptr;
    QDoubleSpinBox* rotationXSpin_ = nullptr;
    QDoubleSpinBox* rotationYSpin_ = nullptr;
    QDoubleSpinBox* rotationZSpin_ = nullptr;
    RobotOsgModelInfo modelInfo_;
    bool loadingTransformUi_ = false;
};

class ROBOTMODELVIEWER_API RobotCadModelPropertyPage : public RobotSceneModelPropertyPage
{
    Q_OBJECT

public:
    explicit RobotCadModelPropertyPage(QWidget* parent = nullptr);

protected:
    void appendSpecializedRows(QFormLayout* form) override;
    void loadSpecializedFields(const RobotOsgModelInfo& info) override;
    void clearSpecializedFields() override;

private:
    QLabel* boundsValue_ = nullptr;
    QLabel* vertexCountValue_ = nullptr;
    QLabel* triangleCountValue_ = nullptr;
};

class ROBOTMODELVIEWER_API RobotPoseWaypointPropertyPage : public RobotSceneModelPropertyPage
{
    Q_OBJECT

public:
    explicit RobotPoseWaypointPropertyPage(QWidget* parent = nullptr);
};

#endif
