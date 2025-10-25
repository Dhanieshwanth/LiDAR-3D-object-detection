#include <iostream>
#include <filesystem>
#include <vector>
#include <memory>
#include "io.hpp"
#include "preprocess.hpp"
#include "segment.hpp"
#include "threadpool.hpp"
#include <pcl/visualization/pcl_visualizer.h>
namespace fs = std::filesystem;
struct ScopedTimer {
    std::string name;
    std::chrono::steady_clock::time_point start;
    ScopedTimer(const std::string &n): name(n), start(std::chrono::steady_clock::now()) {}
    ~ScopedTimer() {
        auto end = std::chrono::steady_clock::now();
        double ms = std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(end - start).count();
        std::cout << "[" << name << "] " << ms << " ms\n";
    }
};
int main(int argc, char** argv) {
    if (argc < 2) {
        std::cout << "Usage: lidar_pipeline <pcd-file-or-dir> [num_threads] [visualize]\n";
        return 1;
    }
    std::string input = argv[1];
    int num_threads = (argc >= 3 ? std::stoi(argv[2]) : std::max(1u, std::thread::hardware_concurrency() - 1));
    bool visualize = (argc >= 4 ? std::stoi(argv[3]) != 0 : false);
    std::vector<std::string> files;
    if (fs::is_directory(input)) {
        for (auto &p : fs::directory_iterator(input))
            if (p.path().extension() == ".pcd") files.push_back(p.path().string());
    } else files.push_back(input);
    ThreadPool pool(num_threads);
    std::vector<std::future<void>> futures;
    for (auto &file : files) {
        futures.push_back(pool.enqueue([file, visualize]() {
            ScopedTimer total("Total:" + file);
            auto cloud = loadPCD(file);
            if (!cloud) return;
            cloud = voxelDownsample(cloud, 0.2f);
            cloud = passthroughCrop(cloud, -2.0f, 3.0f);
            auto dets = removeGroundAndCluster(cloud, 0.2f, 0.5f, 50, 25000);
            std::cout << "File " << file << " -> " << dets.size() << " detections\n";
            if (visualize) {
                pcl::visualization::PCLVisualizer viewer("viewer");
                viewer.addPointCloud(cloud, "cloud");
                int cid = 0;
                for (const auto &d : dets) {
                    pcl::PointXYZ minp(d.min_pt.x(), d.min_pt.y(), d.min_pt.z());
                    pcl::PointXYZ maxp(d.max_pt.x(), d.max_pt.y(), d.max_pt.z());
                    viewer.addCube(minp.x, maxp.x, minp.y, maxp.y, minp.z, maxp.z, 1.0, 0.0, 0.0, "box" + std::to_string(cid++));
                }
                while (!viewer.wasStopped()) {
                    viewer.spinOnce(100);
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                }
            }
        }));
    }
    for (auto &f : futures) f.get();
    std::cout << "All done\n";
    return 0;
}
