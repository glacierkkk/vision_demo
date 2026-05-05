#pragma once

#include <QMainWindow>
#include "pointcloudviewer.h"
#include "pointcloudprocessor.h"
#include "posemanager.h"
#include "coordinatetransform.h"

QT_BEGIN_NAMESPACE
namespace Ui { class MainWindow; }
QT_END_NAMESPACE

class MainWindow : public QMainWindow
{
    Q_OBJECT

public:
    MainWindow(QWidget* parent = nullptr);
    ~MainWindow();

private slots:
    void onLoadPointCloud();
    void onSavePointCloud();
    void onLoadTemplate();
    void onSaveTemplate();

    void onVoxelGridDownsample();
    void onPassThroughFilter();
    void onStatisticalOutlierRemoval();
    void onRadiusOutlierRemoval();

    void onIcpRegistration();
    void onNdtRegistration();
    void onFeatureBasedRegistration();
    void onMatchToTemplate();

    void onAddCoordinateSystem();
    void onRemoveCoordinateSystem();
    void onUpdateTransform();

    void onAddPose();
    void onRemovePose();
    void onUpdatePose();
    void onSavePoses();
    void onLoadPoses();

    void onShowCurrentCloud();
    void onShowTemplateCloud();
    void onShowAlignedCloud();

    void onProcessingProgress(int percent);
    void onProcessingFinished(const QString& message);

private:
    void setupConnections();
    void updateCoordinateSystemList();
    void updatePoseList();

    Ui::MainWindow* ui;
    PointCloudViewer* m_viewer;
    PointCloudProcessor* m_processor;
    PoseManager* m_poseManager;
    CoordinateTransform* m_coordTransform;

    PointCloudPtr m_currentCloud;
    PointCloudPtr m_templateCloud;
    PointCloudPtr m_alignedCloud;
    Pose6D m_currentPose;
};
