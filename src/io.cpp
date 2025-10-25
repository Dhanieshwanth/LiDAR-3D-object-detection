#include "io.hpp"
#include <pcl/io/pcd_io.h>
#include <iostream>
std::shared_ptr<CloudT> loadPCD(const std::string &path) {
    auto cloud = std::make_shared<CloudT>();
    if (pcl::io::loadPCDFile<PointT>(path, *cloud) == -1) {
        std::cerr << "Couldn't read file: " << path << std::endl;
        return nullptr;
    }
    return cloud;
}
