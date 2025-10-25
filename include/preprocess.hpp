#pragma once
#include <pcl/point_cloud.h>
#include <memory>
#include <pcl/point_types.h>
using PointT = pcl::PointXYZ;
using CloudT = pcl::PointCloud<PointT>;
std::shared_ptr<CloudT> voxelDownsample(const std::shared_ptr<CloudT>&input, float leaf_size);
std::shared_ptr<CloudT> passthroughCrop(const std::shared_ptr<CloudT>&input, float min_z, float max_z);
