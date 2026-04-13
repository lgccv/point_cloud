cmake_minimum_required(VERSION 3.2)
project(auto_calib)

set(CMAKE_BUILD_TYPE  "Debug")
add_executable(auto_calib auto_calib.cpp ../pcl_helper.cpp)
target_link_libraries(auto_calib glog::glog ${PCL_LIBRARIES})
target_link_libraries(auto_calib Eigen3::Eigen)
target_include_directories(auto_calib PRIVATE ${PCL_INCLUDE_DIRS})