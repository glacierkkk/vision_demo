#pragma once

#include "common.h"
#include <QObject>
#include <pcl/registration/icp.h>
#include <pcl/registration/ndt.h>

class PointCloudProcessor : public QObject
{
    Q_OBJECT

public:
    explicit PointCloudProcessor(QObject* parent = nullptr);
    ~PointCloudProcessor();

    PointCloudPtr voxelGridDownsample(PointCloudConstPtr cloud, double leaf_size = 0.01);
    PointCloudPtr passThroughFilter(PointCloudConstPtr cloud, const std::string& field,
                                      double min, double max);
    PointCloudPtr statisticalOutlierRemoval(PointCloudConstPtr cloud, int mean_k = 50,
                                             double std_dev_mul = 1.0);
    PointCloudPtr radiusOutlierRemoval(PointCloudConstPtr cloud, double radius = 0.1,
                                        int min_neighbors = 10);

    PointCloudPtr smooth(PointCloudConstPtr cloud, int search_radius = 10);
    PointCloudPtr normalEstimation(PointCloudConstPtr cloud, double radius = 0.03);

    MatchResult icpRegistration(PointCloudConstPtr source, PointCloudConstPtr target,
                                 int max_iterations = 50, double max_correspondence_distance = 0.05,
                                 double transformation_epsilon = 1e-8, double euclidean_fitness_epsilon = 1e-8);

    MatchResult ndtRegistration(PointCloudConstPtr source, PointCloudConstPtr target,
                                 double resolution = 1.0, int max_iterations = 35,
                                 double step_size = 0.1, double transformation_epsilon = 0.01);

    MatchResult featureBasedRegistration(PointCloudConstPtr source, PointCloudConstPtr target,
                                           double normal_radius = 0.03, double feature_radius = 0.05);

    PointCloudPtr alignPointCloud(PointCloudConstPtr cloud, const Eigen::Affine3d& transform);

    void setTemplateCloud(PointCloudConstPtr cloud);
    PointCloudConstPtr getTemplateCloud() const;
    MatchResult matchToTemplate(PointCloudConstPtr scene);

signals:
    void processingProgress(int percent);
    void processingFinished(const QString& message);

private:
    PointCloudPtr m_templateCloud;
};
