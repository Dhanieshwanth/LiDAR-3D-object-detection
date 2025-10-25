#include "segment.hpp"
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/search/kdtree.h>
#include <pcl/common/common.h>
std::vector<Detection> removeGroundAndCluster(const std::shared_ptr<CloudT>& cloud,
                                              float distance_threshold,
                                              float cluster_tolerance,
                                              int min_cluster_size,
                                              int max_cluster_size) {
    std::vector<Detection> results;
    if(!cloud || cloud->empty()) return results;
    pcl::SACSegmentation<PointT> seg;
    pcl::PointIndices::Ptr ground_inliers(new pcl::PointIndices);
    pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setDistanceThreshold(distance_threshold);
    seg.setInputCloud(cloud);
    seg.segment(*ground_inliers, *coefficients);
    pcl::ExtractIndices<PointT> extract;
    extract.setInputCloud(cloud);
    extract.setIndices(ground_inliers);
    extract.setNegative(true);
    auto cloud_no_ground = std::make_shared<CloudT>();
    extract.filter(*cloud_no_ground);
    pcl::search::KdTree<PointT>::Ptr tree(new pcl::search::KdTree<PointT>);
    tree->setInputCloud(cloud_no_ground);
    std::vector<pcl::PointIndices> cluster_indices;
    pcl::EuclideanClusterExtraction<PointT> ec;
    ec.setClusterTolerance(cluster_tolerance);
    ec.setMinClusterSize(min_cluster_size);
    ec.setMaxClusterSize(max_cluster_size);
    ec.setSearchMethod(tree);
    ec.setInputCloud(cloud_no_ground);
    ec.extract(cluster_indices);
    int id = 0;
    for (const auto& indices : cluster_indices) {
        auto cluster = std::make_shared<CloudT>();
        pcl::PointIndices::Ptr pi(new pcl::PointIndices(indices));
        pcl::ExtractIndices<PointT> extract_cluster;
        extract_cluster.setInputCloud(cloud_no_ground);
        extract_cluster.setIndices(pi);
        extract_cluster.setNegative(false);
        extract_cluster.filter(*cluster);
        Eigen::Vector4f min_pt, max_pt;
        pcl::getMinMax3D(*cluster, min_pt, max_pt);
        Detection det{min_pt, max_pt, cluster, id++};
        results.push_back(det);
    }
    return results;
}
