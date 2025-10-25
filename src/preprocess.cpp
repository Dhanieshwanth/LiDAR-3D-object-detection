#include "preprocess.hpp"
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/passthrough.h>
std::shared_ptr<CloudT> voxelDownsample(const std::shared_ptr<CloudT>& input, float leaf_size) {
    auto out = std::make_shared<CloudT>();
    pcl::VoxelGrid<PointT> vg;
    vg.setInputCloud(input);
    vg.setLeafSize(leaf_size, leaf_size, leaf_size);
    vg.filter(*out);
    return out;
}
std::shared_ptr<CloudT> passthroughCrop(const std::shared_ptr<CloudT>& input, float min_z, float max_z) {
    auto out = std::make_shared<CloudT>();
    pcl::PassThrough<PointT> pass;
    pass.setInputCloud(input);
    pass.setFilterFieldName("z");
    pass.setFilterLimits(min_z, max_z);
    pass.filter(*out);
    return out;
}
