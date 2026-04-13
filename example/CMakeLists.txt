cmake_minimum_required(VERSION 3.2)
project(example)

set(CMAKE_BUILD_TYPE  "Debug")

# 编译calibration_camera
add_executable(calibration_camera calibration_camera.cpp ../pcl_helper.cpp)
target_link_libraries(calibration_camera glog::glog ${PCL_LIBRARIES})
target_link_libraries(calibration_camera Eigen3::Eigen)
target_include_directories(calibration_camera PRIVATE ${PCL_INCLUDE_DIRS})