#include "coordinatetransform.h"

CoordinateTransform::CoordinateTransform()
    : m_baseFrame("world")
{
    m_transforms[m_baseFrame] = Eigen::Affine3d::Identity();
}

CoordinateTransform::~CoordinateTransform()
{
}

bool CoordinateTransform::addCoordinateSystem(const QString& name, const Eigen::Affine3d& transform)
{
    if (m_transforms.contains(name)) {
        return false;
    }
    m_transforms[name] = transform;
    return true;
}

bool CoordinateTransform::removeCoordinateSystem(const QString& name)
{
    if (name == m_baseFrame || !m_transforms.contains(name)) {
        return false;
    }
    m_transforms.remove(name);
    return true;
}

bool CoordinateTransform::updateTransform(const QString& from, const QString& to, const Eigen::Affine3d& transform)
{
    if (!m_transforms.contains(from) || !m_transforms.contains(to)) {
        return false;
    }
    Eigen::Affine3d fromToBase = m_transforms[from];
    m_transforms[to] = fromToBase * transform;
    return true;
}

Eigen::Affine3d CoordinateTransform::getTransform(const QString& from, const QString& to) const
{
    if (!m_transforms.contains(from) || !m_transforms.contains(to)) {
        return Eigen::Affine3d::Identity();
    }
    Eigen::Affine3d fromToBase = m_transforms[from];
    Eigen::Affine3d toToBase = m_transforms[to];
    return toToBase.inverse() * fromToBase;
}

Pose6D CoordinateTransform::transformPose(const Pose6D& pose, const QString& from, const QString& to) const
{
    Eigen::Affine3d transform = getTransform(from, to);
    Eigen::Affine3d poseAffine = pose.toAffine3d();
    Eigen::Affine3d transformed = transform * poseAffine;
    return Pose6D::fromAffine3d(transformed);
}

PointCloudPtr CoordinateTransform::transformPointCloud(PointCloudConstPtr cloud, const QString& from, const QString& to) const
{
    PointCloudPtr transformed(new PointCloud());
    Eigen::Affine3d transform = getTransform(from, to);
    pcl::transformPointCloud(*cloud, *transformed, transform);
    return transformed;
}

QList<QString> CoordinateTransform::getCoordinateSystems() const
{
    return m_transforms.keys();
}

bool CoordinateTransform::hasCoordinateSystem(const QString& name) const
{
    return m_transforms.contains(name);
}

void CoordinateTransform::setBaseFrame(const QString& name)
{
    if (m_transforms.contains(name)) {
        m_baseFrame = name;
    }
}

QString CoordinateTransform::getBaseFrame() const
{
    return m_baseFrame;
}
