#pragma once
#include <string>
#include <memory>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
using PointT = pcl::PointXYZ;
using CloudT = pcl::PointCloud<PointT>;
std::shared_ptr<CloudT> loadPCD(const std::string &path);
