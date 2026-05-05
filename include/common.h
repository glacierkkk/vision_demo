#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>

using PointT = pcl::PointXYZRGB;
using PointCloud = pcl::PointCloud<PointT>;
using PointCloudPtr = PointCloud::Ptr;

struct Pose6D {
    double x, y, z;
    double rx, ry, rz;

    Pose6D() : x(0), y(0), z(0), rx(0), ry(0), rz(0) {}

    Pose6D(double x_, double y_, double z_, double rx_, double ry_, double rz_)
        : x(x_), y(y_), z(z_), rx(rx_), ry(ry_), rz(rz_) {}

    Eigen::Affine3d toAffine3d() const {
        Eigen::Affine3d transform = Eigen::Affine3d::Identity();
        transform.translation() << x, y, z;
        transform.rotate(Eigen::AngleAxisd(rz, Eigen::Vector3d::UnitZ()) *
                         Eigen::AngleAxisd(ry, Eigen::Vector3d::UnitY()) *
                         Eigen::AngleAxisd(rx, Eigen::Vector3d::UnitX()));
        return transform;
    }

    static Pose6D fromAffine3d(const Eigen::Affine3d& transform) {
        Pose6D pose;
        pose.x = transform.translation().x();
        pose.y = transform.translation().y();
        pose.z = transform.translation().z();
        Eigen::Vector3d euler = transform.rotation().eulerAngles(2, 1, 0);
        pose.rz = euler[0];
        pose.ry = euler[1];
        pose.rx = euler[2];
        return pose;
    }
};

struct MatchResult {
    bool success;
    Pose6D pose;
    double fitness_score;
    int inliers;

    MatchResult() : success(false), fitness_score(0.0), inliers(0) {}
};
