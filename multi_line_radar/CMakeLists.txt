cmake_minimum_required(VERSION 3.2)

project(multi_line_radar)

set(CMAKE_BUILD_TYPE "Debug")

find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(glog REQUIRED)
set(PCL_DIR "/home/standard/soft/pcl/share/pcl-1.15")
find_package(PCL 1.15 REQUIRED)

if(PCL_FOUND)
    message(STATUS "PCL found!")
    message(STATUS "PCL version: ${PCL_VERSION}")
    message(STATUS "PCL include dirs: ${PCL_INCLUDE_DIRS}")
    message(STATUS "PCL libraries: ${PCL_LIBRARIES}")
else()
    message(FATAL_ERROR "PCL not found!")
endif()

include_directories(${PCL_INCLUDE_DIRS})

add_executable(multi_line_radar multi_line_radar.cpp)
target_link_libraries(multi_line_radar PRIVATE glog::glog Eigen3::Eigen ${PCL_LIBRARIES})

add_executable(computeObstaclePoints computeObstaclePoints.cpp layer_coarse_map.cpp)
target_link_libraries(computeObstaclePoints PRIVATE glog::glog Eigen3::Eigen ${PCL_LIBRARIES})

add_executable(use_of_vector use_of_vector.cpp)
target_link_libraries(use_of_vector PRIVATE glog::glog Eigen3::Eigen ${PCL_LIBRARIES})