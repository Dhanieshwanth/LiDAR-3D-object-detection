cmake_minimum_required(VERSION 3.10)
project(lidar_pipeline VERSION 0.1 LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_BUILD_TYPE Release)
find_package(PCL 1.9 REQUIRED COMPONENTS common io filters segmentation search visualization)
if(NOT PCL_FOUND)
  message(FATAL_ERROR "PCL not found.")
endif()
include_directories(${PCL_INCLUDE_DIRS} include)
link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})
add_executable(lidar_pipeline
  src/main.cpp
  src/io.cpp
  src/preprocess.cpp
  src/segment.cpp
  src/threadpool.cpp
)
target_link_libraries(lidar_pipeline ${PCL_LIBRARIES})
