#pragma once
#include <memory>
#include <vector>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
using PointT = pcl::PointXYZ;
using CloudT = pcl::PointCloud<PointT>;
struct Detection {
    Eigen::Vector4f min_pt, max_pt;
    std::shared_ptr<CloudT> cloud;
    int id;
};
std::vector<Detection> removeGroundAndCluster(const std::shared_ptr<CloudT>& cloud,
                                              float distance_threshold = 0.2f,
                                              float cluster_tolerance = 0.5f,
                                              int min_cluster_size = 50,
                                              int max_cluster_size = 25000);
