#pragma once

#include "common.h"
#include <QString>
#include <QMap>

class CoordinateTransform
{
public:
    CoordinateTransform();
    ~CoordinateTransform();

    bool addCoordinateSystem(const QString& name, const Eigen::Affine3d& transform = Eigen::Affine3d::Identity());
    bool removeCoordinateSystem(const QString& name);
    bool updateTransform(const QString& from, const QString& to, const Eigen::Affine3d& transform);

    Eigen::Affine3d getTransform(const QString& from, const QString& to) const;
    Pose6D transformPose(const Pose6D& pose, const QString& from, const QString& to) const;
    PointCloudPtr transformPointCloud(PointCloudConstPtr cloud, const QString& from, const QString& to) const;

    QList<QString> getCoordinateSystems() const;
    bool hasCoordinateSystem(const QString& name) const;

    void setBaseFrame(const QString& name);
    QString getBaseFrame() const;

private:
    QString m_baseFrame;
    QMap<QString, Eigen::Affine3d> m_transforms;
};
