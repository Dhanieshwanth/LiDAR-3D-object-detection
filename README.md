# LiDAR Pipeline (C++17 + PCL)

## Requirements
- Ubuntu or similar (tested on Ubuntu)
- PCL >= 1.9 + dev headers
- CMake >= 3.10
- compiler supporting C++17 (g++ 9+ recommended)

## Build
mkdir build && cd build
cmake ..
make -j

## Run
./lidar_pipeline <path/to/file.pcd>
or run with directory of PCDs:
./lidar_pipeline /path/to/pcd_folder 4 1
(last args: num_threads, visualize_flag)

## Notes
- Tweak parameters in `removeGroundAndCluster(...)` (distance_threshold, cluster_tolerance) to fit your sensor and dataset.
- Use profiling to measure baseline and improvements (gprof / perf / vtune).
- To integrate with ROS2: replace PCD loader with `sensor_msgs::PointCloud2` subscriber and publish detections.