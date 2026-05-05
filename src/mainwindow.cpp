#include "mainwindow.h"
#include "ui_mainwindow.h"
#include <QFileDialog>
#include <QMessageBox>
#include <pcl/io/pcd_io.h>
#include <pcl/io/ply_io.h>

MainWindow::MainWindow(QWidget* parent)
    : QMainWindow(parent)
    , ui(new Ui::MainWindow)
    , m_viewer(nullptr)
    , m_processor(nullptr)
    , m_poseManager(nullptr)
    , m_coordTransform(nullptr)
{
    ui->setupUi(this);

    m_viewer = new PointCloudViewer(this);
    ui->viewerLayout->addWidget(m_viewer);

    m_processor = new PointCloudProcessor(this);
    m_coordTransform = new CoordinateTransform();
    m_poseManager = new PoseManager(this);
    m_poseManager->setCoordinateTransform(m_coordTransform);

    m_coordTransform->addCoordinateSystem("camera");
    m_coordTransform->addCoordinateSystem("robot_base");
    m_coordTransform->addCoordinateSystem("tool");

    setupConnections();
    updateCoordinateSystemList();
    updatePoseList();

    setWindowTitle("3D Vision Guide System");
}

MainWindow::~MainWindow()
{
    delete ui;
}

void MainWindow::setupConnections()
{
    connect(ui->actionLoad_Point_Cloud, &QAction::triggered, this, &MainWindow::onLoadPointCloud);
    connect(ui->actionSave_Point_Cloud, &QAction::triggered, this, &MainWindow::onSavePointCloud);
    connect(ui->actionLoad_Template, &QAction::triggered, this, &MainWindow::onLoadTemplate);
    connect(ui->actionSave_Template, &QAction::triggered, this, &MainWindow::onSaveTemplate);
    connect(ui->actionExit, &QAction::triggered, this, &QWidget::close);

    connect(ui->btnVoxelGrid, &QPushButton::clicked, this, &MainWindow::onVoxelGridDownsample);
    connect(ui->btnPassThrough, &QPushButton::clicked, this, &MainWindow::onPassThroughFilter);
    connect(ui->btnStatisticalOutlier, &QPushButton::clicked, this, &MainWindow::onStatisticalOutlierRemoval);
    connect(ui->btnRadiusOutlier, &QPushButton::clicked, this, &MainWindow::onRadiusOutlierRemoval);

    connect(ui->btnICP, &QPushButton::clicked, this, &MainWindow::onIcpRegistration);
    connect(ui->btnNDT, &QPushButton::clicked, this, &MainWindow::onNdtRegistration);
    connect(ui->btnFeatureBased, &QPushButton::clicked, this, &MainWindow::onFeatureBasedRegistration);
    connect(ui->btnMatchTemplate, &QPushButton::clicked, this, &MainWindow::onMatchToTemplate);

    connect(ui->btnAddCoordSystem, &QPushButton::clicked, this, &MainWindow::onAddCoordinateSystem);
    connect(ui->btnRemoveCoordSystem, &QPushButton::clicked, this, &MainWindow::onRemoveCoordinateSystem);
    connect(ui->btnUpdateTransform, &QPushButton::clicked, this, &MainWindow::onUpdateTransform);

    connect(ui->btnAddPose, &QPushButton::clicked, this, &MainWindow::onAddPose);
    connect(ui->btnRemovePose, &QPushButton::clicked, this, &MainWindow::onRemovePose);
    connect(ui->btnUpdatePose, &QPushButton::clicked, this, &MainWindow::onUpdatePose);
    connect(ui->btnSavePoses, &QPushButton::clicked, this, &MainWindow::onSavePoses);
    connect(ui->btnLoadPoses, &QPushButton::clicked, this, &MainWindow::onLoadPoses);

    connect(ui->btnShowCurrent, &QPushButton::clicked, this, &MainWindow::onShowCurrentCloud);
    connect(ui->btnShowTemplate, &QPushButton::clicked, this, &MainWindow::onShowTemplateCloud);
    connect(ui->btnShowAligned, &QPushButton::clicked, this, &MainWindow::onShowAlignedCloud);

    connect(m_processor, &PointCloudProcessor::processingProgress, this, &MainWindow::onProcessingProgress);
    connect(m_processor, &PointCloudProcessor::processingFinished, this, &MainWindow::onProcessingFinished);
}

void MainWindow::onLoadPointCloud()
{
    QString filename = QFileDialog::getOpenFileName(this, "Load Point Cloud", "",
        "Point Cloud Files (*.pcd *.ply *.obj);;All Files (*)");
    if (filename.isEmpty()) return;

    m_currentCloud.reset(new PointCloud());
    std::string stdFilename = filename.toStdString();

    if (filename.endsWith(".pcd", Qt::CaseInsensitive)) {
        if (pcl::io::loadPCDFile(stdFilename, *m_currentCloud) == -1) {
            QMessageBox::warning(this, "Error", "Failed to load PCD file");
            return;
        }
    } else if (filename.endsWith(".ply", Qt::CaseInsensitive)) {
        if (pcl::io::loadPLYFile(stdFilename, *m_currentCloud) == -1) {
            QMessageBox::warning(this, "Error", "Failed to load PLY file");
            return;
        }
    }

    onShowCurrentCloud();
    ui->statusBar->showMessage(QString("Loaded: %1 points").arg(m_currentCloud->size()));
}

void MainWindow::onSavePointCloud()
{
    if (!m_currentCloud) return;

    QString filename = QFileDialog::getSaveFileName(this, "Save Point Cloud", "",
        "PCD Files (*.pcd);;PLY Files (*.ply);;All Files (*)");
    if (filename.isEmpty()) return;

    std::string stdFilename = filename.toStdString();
    if (filename.endsWith(".pcd", Qt::CaseInsensitive)) {
        pcl::io::savePCDFileASCII(stdFilename, *m_currentCloud);
    } else if (filename.endsWith(".ply", Qt::CaseInsensitive)) {
        pcl::io::savePLYFileASCII(stdFilename, *m_currentCloud);
    }
}

void MainWindow::onLoadTemplate()
{
    QString filename = QFileDialog::getOpenFileName(this, "Load Template", "",
        "Point Cloud Files (*.pcd *.ply);;All Files (*)");
    if (filename.isEmpty()) return;

    m_templateCloud.reset(new PointCloud());
    std::string stdFilename = filename.toStdString();

    if (filename.endsWith(".pcd", Qt::CaseInsensitive)) {
        pcl::io::loadPCDFile(stdFilename, *m_templateCloud);
    } else if (filename.endsWith(".ply", Qt::CaseInsensitive)) {
        pcl::io::loadPLYFile(stdFilename, *m_templateCloud);
    }

    m_processor->setTemplateCloud(m_templateCloud);
    onShowTemplateCloud();
}

void MainWindow::onSaveTemplate()
{
    if (!m_templateCloud) return;

    QString filename = QFileDialog::getSaveFileName(this, "Save Template", "",
        "PCD Files (*.pcd);;PLY Files (*.ply)");
    if (filename.isEmpty()) return;

    std::string stdFilename = filename.toStdString();
    if (filename.endsWith(".pcd", Qt::CaseInsensitive)) {
        pcl::io::savePCDFileASCII(stdFilename, *m_templateCloud);
    } else if (filename.endsWith(".ply", Qt::CaseInsensitive)) {
        pcl::io::savePLYFileASCII(stdFilename, *m_templateCloud);
    }
}

void MainWindow::onVoxelGridDownsample()
{
    if (!m_currentCloud) return;
    double leaf_size = ui->spinLeafSize->value();
    m_currentCloud = m_processor->voxelGridDownsample(m_currentCloud, leaf_size);
    onShowCurrentCloud();
}

void MainWindow::onPassThroughFilter()
{
    if (!m_currentCloud) return;
    std::string field = ui->comboField->currentText().toStdString();
    double min = ui->spinMin->value();
    double max = ui->spinMax->value();
    m_currentCloud = m_processor->passThroughFilter(m_currentCloud, field, min, max);
    onShowCurrentCloud();
}

void MainWindow::onStatisticalOutlierRemoval()
{
    if (!m_currentCloud) return;
    int mean_k = ui->spinMeanK->value();
    double std_dev = ui->spinStdDev->value();
    m_currentCloud = m_processor->statisticalOutlierRemoval(m_currentCloud, mean_k, std_dev);
    onShowCurrentCloud();
}

void MainWindow::onRadiusOutlierRemoval()
{
    if (!m_currentCloud) return;
    double radius = ui->spinRadius->value();
    int min_neighbors = ui->spinMinNeighbors->value();
    m_currentCloud = m_processor->radiusOutlierRemoval(m_currentCloud, radius, min_neighbors);
    onShowCurrentCloud();
}

void MainWindow::onIcpRegistration()
{
    if (!m_currentCloud || !m_templateCloud) return;

    MatchResult result = m_processor->icpRegistration(m_currentCloud, m_templateCloud);
    if (result.success) {
        m_currentPose = result.pose;
        m_alignedCloud = m_processor->alignPointCloud(m_currentCloud, result.pose.toAffine3d());
        onShowAlignedCloud();
        QString msg = QString("ICP Success! Fitness: %1\nPose: [x:%2 y:%3 z:%4 rx:%5 ry:%6 rz:%7]")
            .arg(result.fitness_score)
            .arg(result.pose.x).arg(result.pose.y).arg(result.pose.z)
            .arg(result.pose.rx).arg(result.pose.ry).arg(result.pose.rz);
        QMessageBox::information(this, "ICP Registration", msg);
    } else {
        QMessageBox::warning(this, "ICP Registration", "ICP failed to converge!");
    }
}

void MainWindow::onNdtRegistration()
{
    if (!m_currentCloud || !m_templateCloud) return;

    MatchResult result = m_processor->ndtRegistration(m_currentCloud, m_templateCloud);
    if (result.success) {
        m_currentPose = result.pose;
        m_alignedCloud = m_processor->alignPointCloud(m_currentCloud, result.pose.toAffine3d());
        onShowAlignedCloud();
        QMessageBox::information(this, "NDT Registration", "NDT registration successful!");
    }
}

void MainWindow::onFeatureBasedRegistration()
{
    if (!m_currentCloud || !m_templateCloud) return;

    MatchResult result = m_processor->featureBasedRegistration(m_currentCloud, m_templateCloud);
    if (result.success) {
        m_currentPose = result.pose;
        m_alignedCloud = m_processor->alignPointCloud(m_currentCloud, result.pose.toAffine3d());
        onShowAlignedCloud();
        QMessageBox::information(this, "Feature Registration", "Feature-based registration successful!");
    }
}

void MainWindow::onMatchToTemplate()
{
    if (!m_currentCloud || !m_templateCloud) return;

    MatchResult result = m_processor->matchToTemplate(m_currentCloud);
    if (result.success) {
        m_currentPose = result.pose;
        m_alignedCloud = m_processor->alignPointCloud(m_currentCloud, result.pose.toAffine3d());
        onShowAlignedCloud();
        QString msg = QString("Template Match Success! Fitness: %1\nPose: [x:%2 y:%3 z:%4]")
            .arg(result.fitness_score)
            .arg(result.pose.x).arg(result.pose.y).arg(result.pose.z);
        QMessageBox::information(this, "Template Match", msg);
    } else {
        QMessageBox::warning(this, "Template Match", "Failed to match template!");
    }
}

void MainWindow::onAddCoordinateSystem()
{
    QString name = ui->editCoordSystemName->text();
    if (name.isEmpty()) return;

    Pose6D pose;
    pose.x = ui->spinCoordX->value();
    pose.y = ui->spinCoordY->value();
    pose.z = ui->spinCoordZ->value();
    pose.rx = ui->spinCoordRx->value();
    pose.ry = ui->spinCoordRy->value();
    pose.rz = ui->spinCoordRz->value();

    m_coordTransform->addCoordinateSystem(name, pose.toAffine3d());
    updateCoordinateSystemList();
}

void MainWindow::onRemoveCoordinateSystem()
{
    QString name = ui->comboCoordSystem->currentText();
    m_coordTransform->removeCoordinateSystem(name);
    updateCoordinateSystemList();
}

void MainWindow::onUpdateTransform()
{
    QString from = ui->comboFromFrame->currentText();
    QString to = ui->comboToFrame->currentText();

    Pose6D pose;
    pose.x = ui->spinTransX->value();
    pose.y = ui->spinTransY->value();
    pose.z = ui->spinTransZ->value();
    pose.rx = ui->spinTransRx->value();
    pose.ry = ui->spinTransRy->value();
    pose.rz = ui->spinTransRz->value();

    m_coordTransform->updateTransform(from, to, pose.toAffine3d());
}

void MainWindow::onAddPose()
{
    QString name = ui->editPoseName->text();
    if (name.isEmpty()) return;

    Pose6D pose;
    pose.x = ui->spinPoseX->value();
    pose.y = ui->spinPoseY->value();
    pose.z = ui->spinPoseZ->value();
    pose.rx = ui->spinPoseRx->value();
    pose.ry = ui->spinPoseRy->value();
    pose.rz = ui->spinPoseRz->value();

    QString frame = ui->comboPoseFrame->currentText();
    m_poseManager->addPose(name, pose, frame);
    updatePoseList();
}

void MainWindow::onRemovePose()
{
    QString name = ui->comboPoseList->currentText();
    m_poseManager->removePose(name);
    updatePoseList();
}

void MainWindow::onUpdatePose()
{
    QString name = ui->comboPoseList->currentText();
    if (name.isEmpty()) return;

    Pose6D pose;
    pose.x = ui->spinPoseX->value();
    pose.y = ui->spinPoseY->value();
    pose.z = ui->spinPoseZ->value();
    pose.rx = ui->spinPoseRx->value();
    pose.ry = ui->spinPoseRy->value();
    pose.rz = ui->spinPoseRz->value();

    m_poseManager->updatePose(name, pose);
}

void MainWindow::onSavePoses()
{
    QString filename = QFileDialog::getSaveFileName(this, "Save Poses", "", "JSON Files (*.json)");
    if (!filename.isEmpty()) {
        m_poseManager->savePoses(filename);
    }
}

void MainWindow::onLoadPoses()
{
    QString filename = QFileDialog::getOpenFileName(this, "Load Poses", "", "JSON Files (*.json)");
    if (!filename.isEmpty()) {
        m_poseManager->loadPoses(filename);
        updatePoseList();
    }
}

void MainWindow::onShowCurrentCloud()
{
    if (m_currentCloud) {
        m_viewer->setPointCloud(m_currentCloud, "current");
        m_viewer->refresh();
    }
}

void MainWindow::onShowTemplateCloud()
{
    if (m_templateCloud) {
        m_viewer->setPointCloud(m_templateCloud, "template");
        m_viewer->refresh();
    }
}

void MainWindow::onShowAlignedCloud()
{
    m_viewer->clearAll();
    if (m_templateCloud) {
        m_viewer->addPointCloud(m_templateCloud, "template", QColor(0, 255, 0));
    }
    if (m_alignedCloud) {
        m_viewer->addPointCloud(m_alignedCloud, "aligned", QColor(255, 0, 0));
    }
    m_viewer->refresh();
}

void MainWindow::onProcessingProgress(int percent)
{
    ui->progressBar->setValue(percent);
}

void MainWindow::onProcessingFinished(const QString& message)
{
    ui->statusBar->showMessage(message);
}

void MainWindow::updateCoordinateSystemList()
{
    QStringList systems = m_coordTransform->getCoordinateSystems();
    ui->comboCoordSystem->clear();
    ui->comboFromFrame->clear();
    ui->comboToFrame->clear();
    ui->comboPoseFrame->clear();
    ui->comboCoordSystem->addItems(systems);
    ui->comboFromFrame->addItems(systems);
    ui->comboToFrame->addItems(systems);
    ui->comboPoseFrame->addItems(systems);
}

void MainWindow::updatePoseList()
{
    QStringList poses = m_poseManager->getPoseNames();
    ui->comboPoseList->clear();
    ui->comboPoseList->addItems(poses);
}
