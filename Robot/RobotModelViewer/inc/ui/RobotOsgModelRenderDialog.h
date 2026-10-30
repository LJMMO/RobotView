#ifndef _ROBOTVIEW_OSG_MODEL_RENDER_DIALOG_H_
#define _ROBOTVIEW_OSG_MODEL_RENDER_DIALOG_H_
#include "RobotExport.h"

#include "ui/osg/RobotOsgModelInfo.h"

#include <QColor>
#include <QDialog>
#include <QList>

class QComboBox;
class QLabel;
class QPushButton;
class QRadioButton;

class ROBOTMODELVIEWER_API RobotOsgModelRenderDialog : public QDialog
{
    Q_OBJECT

public:
    explicit RobotOsgModelRenderDialog(QWidget* parent = nullptr);

    void setSceneModels(const QList<RobotOsgModelInfo>& models);

signals:
    void applyColorRequested(const QString& modelId, const QColor& color);
    void applyTextureRequested(const QString& modelId, const QString& imagePath);
    void clearRenderRequested(const QString& modelId);

private slots:
    void onBrowseTexture();
    void onChooseColor();
    void onApply();
    void onClearRender();
    void onModeChanged();

private:
    void setupUi();
    void updateModeWidgets();
    QString selectedModelId() const;

    QComboBox* modelCombo_ = nullptr;
    QRadioButton* colorModeRadio_ = nullptr;
    QRadioButton* textureModeRadio_ = nullptr;
    QPushButton* colorButton_ = nullptr;
    QPushButton* textureBrowseButton_ = nullptr;
    QLabel* texturePathLabel_ = nullptr;
    QPushButton* applyButton_ = nullptr;
    QColor currentColor_;
    QString texturePath_;
};

#endif // _ROBOTVIEW_OSG_MODEL_RENDER_DIALOG_H_
