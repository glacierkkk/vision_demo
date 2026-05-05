#include "pointcloudprocessor.h"
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/surface/mls.h>
#include <pcl/features/normal_3d.h>
#include <pcl/features/fpfh.h>
#include <pcl/registration/ia_ransac.h>
#include <pcl/search/kdtree.h>
#include <pcl/common/transforms.h>

PointCloudProcessor::PointCloudProcessor(QObject* parent)
    : QObject(parent)
{
}

PointCloudProcessor::~PointCloudProcessor()
{
}

PointCloudPtr PointCloudProcessor::voxelGridDownsample(PointCloudConstPtr cloud, double leaf_size)
{
    PointCloudPtr output(new PointCloud());
    pcl::VoxelGrid<PointT> grid;
    grid.setInputCloud(cloud);
    grid.setLeafSize(leaf_size, leaf_size, leaf_size);
    grid.filter(*output);
    emit processingProgress(100);
    return output;
}

PointCloudPtr PointCloudProcessor::passThroughFilter(PointCloudConstPtr cloud, const std::string& field,
                                                     double min, double max)
{
    PointCloudPtr output(new PointCloud());
    pcl::PassThrough<PointT> pass;
    pass.setInputCloud(cloud);
    pass.setFilterFieldName(field);
    pass.setFilterLimits(min, max);
    pass.filter(*output);
    return output;
}

PointCloudPtr PointCloudProcessor::statisticalOutlierRemoval(PointCloudConstPtr cloud, int mean_k, double std_dev_mul)
{
    PointCloudPtr output(new PointCloud());
    pcl::StatisticalOutlierRemoval<PointT> sor;
    sor.setInputCloud(cloud);
    sor.setMeanK(mean_k);
    sor.setStddevMulThresh(std_dev_mul);
    sor.filter(*output);
    return output;
}

PointCloudPtr PointCloudProcessor::radiusOutlierRemoval(PointCloudConstPtr cloud, double radius, int min_neighbors)
{
    PointCloudPtr output(new PointCloud());
    pcl::RadiusOutlierRemoval<PointT> ror;
    ror.setInputCloud(cloud);
    ror.setRadiusSearch(radius);
    ror.setMinNeighborsInRadius(min_neighbors);
    ror.filter(*output);
    return output;
}

PointCloudPtr PointCloudProcessor::smooth(PointCloudConstPtr cloud, int search_radius)
{
    PointCloudPtr output(new PointCloud());
    pcl::MovingLeastSquares<PointT, PointT> mls;
    pcl::search::KdTree<PointT>::Ptr tree(new pcl::search::KdTree<PointT>());
    mls.setInputCloud(cloud);
    mls.setPolynomialOrder(2);
    mls.setSearchMethod(tree);
    mls.setSearchRadius(search_radius);
    mls.process(*output);
    return output;
}

PointCloudPtr PointCloudProcessor::normalEstimation(PointCloudConstPtr cloud, double radius)
{
    PointCloudPtr output(new PointCloud(*cloud));
    pcl::NormalEstimation<PointT, pcl::Normal> ne;
    pcl::search::KdTree<PointT>::Ptr tree(new pcl::search::KdTree<PointT>());
    ne.setInputCloud(cloud);
    ne.setSearchMethod(tree);
    ne.setRadiusSearch(radius);
    pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>());
    ne.compute(*normals);
    return output;
}

MatchResult PointCloudProcessor::icpRegistration(PointCloudConstPtr source, PointCloudConstPtr target,
                                                 int max_iterations, double max_correspondence_distance,
                                                 double transformation_epsilon, double euclidean_fitness_epsilon)
{
    MatchResult result;
    pcl::IterativeClosestPoint<PointT, PointT> icp;
    icp.setInputSource(source);
    icp.setInputTarget(target);
    icp.setMaximumIterations(max_iterations);
    icp.setMaxCorrespondenceDistance(max_correspondence_distance);
    icp.setTransformationEpsilon(transformation_epsilon);
    icp.setEuclideanFitnessEpsilon(euclidean_fitness_epsilon);

    PointCloudPtr aligned(new PointCloud());
    icp.align(*aligned);

    result.success = icp.hasConverged();
    result.fitness_score = icp.getFitnessScore();
    Eigen::Affine3d transform(icp.getFinalTransformation().cast<double>());
    result.pose = Pose6D::fromAffine3d(transform);
    result.inliers = aligned->size();

    return result;
}

MatchResult PointCloudProcessor::ndtRegistration(PointCloudConstPtr source, PointCloudConstPtr target,
                                               double resolution, int max_iterations, double step_size,
                                               double transformation_epsilon)
{
    MatchResult result;
    pcl::NormalDistributionsTransform<PointT, PointT> ndt;
    ndt.setResolution(resolution);
    ndt.setMaximumIterations(max_iterations);
    ndt.setStepSize(step_size);
    ndt.setTransformationEpsilon(transformation_epsilon);
    ndt.setInputSource(source);
    ndt.setInputTarget(target);

    PointCloudPtr aligned(new PointCloud());
    ndt.align(*aligned);

    result.success = ndt.hasConverged();
    result.fitness_score = ndt.getFitnessScore();
    Eigen::Affine3d transform(ndt.getFinalTransformation().cast<double>());
    result.pose = Pose6D::fromAffine3d(transform);
    result.inliers = aligned->size();

    return result;
}

MatchResult PointCloudProcessor::featureBasedRegistration(PointCloudConstPtr source, PointCloudConstPtr target,
                                                         double normal_radius, double feature_radius)
{
    MatchResult result;

    pcl::FPFHEstimation<PointT, pcl::Normal, pcl::FPFHSignature33> fpfh;
    pcl::search::KdTree<PointT>::Ptr tree(new pcl::search::KdTree<PointT>());

    pcl::PointCloud<pcl::Normal>::Ptr source_normals(new pcl::PointCloud<pcl::Normal>());
    pcl::PointCloud<pcl::Normal>::Ptr target_normals(new pcl::PointCloud<pcl::Normal>());
    pcl::NormalEstimation<PointT, pcl::Normal> ne;
    ne.setSearchMethod(tree);
    ne.setRadiusSearch(normal_radius);

    ne.setInputCloud(source);
    ne.compute(*source_normals);

    ne.setInputCloud(target);
    ne.compute(*target_normals);

    pcl::PointCloud<pcl::FPFHSignature33>::Ptr source_features(new pcl::PointCloud<pcl::FPFHSignature33>());
    pcl::PointCloud<pcl::FPFHSignature33>::Ptr target_features(new pcl::PointCloud<pcl::FPFHSignature33>());
    fpfh.setSearchMethod(tree);
    fpfh.setRadiusSearch(feature_radius);

    fpfh.setInputCloud(source);
    fpfh.setInputNormals(source_normals);
    fpfh.compute(*source_features);

    fpfh.setInputCloud(target);
    fpfh.setInputNormals(target_normals);
    fpfh.compute(*target_features);

    pcl::SampleConsensusInitialAlignment<PointT, PointT, pcl::FPFHSignature33> sac_ia;
    sac_ia.setInputSource(source);
    sac_ia.setSourceFeatures(source_features);
    sac_ia.setInputTarget(target);
    sac_ia.setTargetFeatures(target_features);
    sac_ia.setMinSampleDistance(0.05f);
    sac_ia.setMaxCorrespondenceDistance(0.1);
    sac_ia.setMaximumIterations(1000);

    PointCloudPtr aligned(new PointCloud());
    sac_ia.align(*aligned);

    result.success = sac_ia.hasConverged();
    result.fitness_score = sac_ia.getFitnessScore();
    Eigen::Affine3d transform(sac_ia.getFinalTransformation().cast<double>());
    result.pose = Pose6D::fromAffine3d(transform);
    result.inliers = aligned->size();

    return result;
}

PointCloudPtr PointCloudProcessor::alignPointCloud(PointCloudConstPtr cloud, const Eigen::Affine3d& transform)
{
    PointCloudPtr aligned(new PointCloud());
    pcl::transformPointCloud(*cloud, *aligned, transform);
    return aligned;
}

void PointCloudProcessor::setTemplateCloud(PointCloudConstPtr cloud)
{
    m_templateCloud = cloud;
}

PointCloudConstPtr PointCloudProcessor::getTemplateCloud() const
{
    return m_templateCloud;
}

MatchResult PointCloudProcessor::matchToTemplate(PointCloudConstPtr scene)
{
    MatchResult result;
    if (!m_templateCloud) {
        result.success = false;
        return result;
    }

    PointCloudPtr downsampled_scene = voxelGridDownsample(scene, 0.005);
    PointCloudPtr downsampled_template = voxelGridDownsample(m_templateCloud, 0.005);

    result = featureBasedRegistration(downsampled_template, downsampled_scene);

    if (result.success) {
        result = icpRegistration(m_templateCloud, scene, 100, 0.03);
    }

    return result;
}
