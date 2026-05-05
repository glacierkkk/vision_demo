#include "pointcloudviewer.h"
#include <QVBoxLayout>
#include <QResizeEvent>

PointCloudViewer::PointCloudViewer(QWidget* parent)
    : QWidget(parent)
{
    m_visualizer.reset(new pcl::visualization::PCLVisualizer("viewer", false));
    m_visualizer->setBackgroundColor(0.1, 0.1, 0.1);
    m_visualizer->addCoordinateSystem(1.0);
    m_visualizer->initCameraParameters();

    m_renderWindow = m_visualizer->getRenderWindow();

    QVBoxLayout* layout = new QVBoxLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);

    QWidget* container = QWidget::createWindowContainer(
        QWidget::find(m_renderWindow->GetGenericWindowId()), this);
    layout->addWidget(container);
}

PointCloudViewer::~PointCloudViewer()
{
}

void PointCloudViewer::setPointCloud(PointCloudConstPtr cloud, const QString& name)
{
    clearAll();
    addPointCloud(cloud, name);
}

void PointCloudViewer::addPointCloud(PointCloudConstPtr cloud, const QString& name, const QColor& color)
{
    if (!cloud) return;

    m_clouds[name] = cloud;

    pcl::visualization::PointCloudColorHandlerCustom<PointT> color_handler(
        cloud, color.red(), color.green(), color.blue());

    m_visualizer->addPointCloud<PointT>(cloud, color_handler, name.toStdString());
    m_visualizer->setPointCloudRenderingProperties(
        pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 2, name.toStdString());
}

void PointCloudViewer::removePointCloud(const QString& name)
{
    m_visualizer->removePointCloud(name.toStdString());
    m_clouds.remove(name);
}

void PointCloudViewer::clearAll()
{
    m_visualizer->removeAllPointClouds();
    m_visualizer->removeAllShapes();
    m_clouds.clear();
}

void PointCloudViewer::setBackgroundColor(const QColor& color)
{
    m_visualizer->setBackgroundColor(
        color.redF(), color.greenF(), color.blueF());
}

void PointCloudViewer::setPointSize(int size)
{
    for (auto it = m_clouds.begin(); it != m_clouds.end(); ++it) {
        m_visualizer->setPointCloudRenderingProperties(
            pcl::visualization::PCL_VISUALIZER_POINT_SIZE, size, it.key().toStdString());
    }
}

void PointCloudViewer::showCoordinateSystem(bool show, double scale)
{
    if (show) {
        m_visualizer->addCoordinateSystem(scale);
    } else {
        m_visualizer->removeCoordinateSystem();
    }
}

void PointCloudViewer::setCameraPosition(double x, double y, double z, double view_x, double view_y, double view_z)
{
    m_visualizer->setCameraPosition(x, y, z, view_x, view_y, view_z, 0, 0, 1);
}

void PointCloudViewer::addLine(const Eigen::Vector3d& p1, const Eigen::Vector3d& p2, const QColor& color, const QString& name)
{
    m_visualizer->addLine(
        pcl::PointXYZ(p1.x(), p1.y(), p1.z()),
        pcl::PointXYZ(p2.x(), p2.y(), p2.z()),
        color.redF(), color.greenF(), color.blueF(),
        name.toStdString());
}

void PointCloudViewer::addSphere(const Eigen::Vector3d& center, double radius, const QColor& color, const QString& name)
{
    m_visualizer->addSphere(
        pcl::PointXYZ(center.x(), center.y(), center.z()),
        radius,
        color.redF(), color.greenF(), color.blueF(),
        name.toStdString());
}

void PointCloudViewer::addArrow(const Eigen::Vector3d& start, const Eigen::Vector3d& end, const QColor& color, const QString& name)
{
    m_visualizer->addArrow(
        pcl::PointXYZ(start.x(), start.y(), start.z()),
        pcl::PointXYZ(end.x(), end.y(), end.z()),
        color.redF(), color.greenF(), color.blueF(),
        name.toStdString());
}

void PointCloudViewer::refresh()
{
    m_renderWindow->Render();
}

void PointCloudViewer::resizeEvent(QResizeEvent* event)
{
    QWidget::resizeEvent(event);
    if (m_renderWindow) {
        m_renderWindow->SetSize(event->size().width(), event->size().height());
    }
}
