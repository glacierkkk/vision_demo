#pragma once

#include "common.h"
#include <QWidget>
#include <pcl/visualization/pcl_visualizer.h>
#include <vtkRenderWindow.h>

class PointCloudViewer : public QWidget
{
    Q_OBJECT

public:
    explicit PointCloudViewer(QWidget* parent = nullptr);
    ~PointCloudViewer();

    void setPointCloud(PointCloudConstPtr cloud, const QString& name = "cloud");
    void addPointCloud(PointCloudConstPtr cloud, const QString& name, const QColor& color = Qt::white);
    void removePointCloud(const QString& name);
    void clearAll();

    void setBackgroundColor(const QColor& color);
    void setPointSize(int size);
    void showCoordinateSystem(bool show, double scale = 1.0);
    void setCameraPosition(double x, double y, double z, double view_x, double view_y, double view_z);

    void addLine(const Eigen::Vector3d& p1, const Eigen::Vector3d& p2, const QColor& color, const QString& name);
    void addSphere(const Eigen::Vector3d& center, double radius, const QColor& color, const QString& name);
    void addArrow(const Eigen::Vector3d& start, const Eigen::Vector3d& end, const QColor& color, const QString& name);

    void refresh();

protected:
    void resizeEvent(QResizeEvent* event) override;

private:
    pcl::visualization::PCLVisualizer::Ptr m_visualizer;
    vtkSmartPointer<vtkRenderWindow> m_renderWindow;
    QMap<QString, PointCloudConstPtr> m_clouds;
};
