cmake_minimum_required(VERSION 3.2)

project(main)

find_package(EIGEN)
find_package(glog REQUIRED)
set(PCL_DIR "/home/standard/soft/pcl/share/pcl-1.15")
find_package(PCL 1.15 REQUIRED)
set(CMAKE_BUILD_TYPE "Debug")
if(PCL_FOUND)
    message(STATUS "PCL found!")
    message(STATUS "PCL version: ${PCL_VERSION}")
    message(STATUS "PCL include dirs: ${PCL_INCLUDE_DIRS}")
    message(STATUS "PCL libraries: ${PCL_LIBRARIES}")
else()
    message(FATAL_ERROR "PCL not found!")
endif()

add_executable(main main.cpp pcl_helper.cpp)

include_directories(${EIGEN3_INCLUDE_DIR})
target_link_libraries(main ${EIGEN_LIBRARIES} glog::glog ${PCL_LIBRARIES})
target_include_directories(main PRIVATE ${PCL_INCLUDE_DIRS})
target_compile_definitions(main PRIVATE ${PCL_DEFINITIONS})


add_executable(show_rectangle_3d show_rectangle_3d.cpp pcl_helper.cpp)
target_link_libraries(show_rectangle_3d ${EIGEN_LIBRARIES} glog::glog ${PCL_LIBRARIES})
target_include_directories(show_rectangle_3d PRIVATE ${PCL_INCLUDE_DIRS})
target_compile_definitions(show_rectangle_3d PRIVATE ${PCL_DEFINITIONS})

add_executable(test test.cpp)
target_link_libraries(test glog::glog)
target_link_libraries(test Eigen3::Eigen)



set(CMAKE_BUILD_TYPE  "Debug")
add_executable(depth_camera_test depth_camera_test.cpp pcl_helper.cpp)
target_link_libraries(depth_camera_test glog::glog ${PCL_LIBRARIES})
target_link_libraries(depth_camera_test Eigen3::Eigen)
target_include_directories(depth_camera_test PRIVATE ${PCL_INCLUDE_DIRS})


set(CMAKE_BUILD_TYPE  "Debug")
add_executable(calib calib.cpp pcl_helper.cpp)
target_link_libraries(calib glog::glog ${PCL_LIBRARIES})
target_link_libraries(calib Eigen3::Eigen)
target_include_directories(calib PRIVATE ${PCL_INCLUDE_DIRS})

# set(CMAKE_BUILD_TYPE  "Debug")
# add_executable(auto_calib auto_calib.cpp pcl_helper.cpp)
# target_link_libraries(auto_calib glog::glog ${PCL_LIBRARIES})
# target_link_libraries(auto_calib Eigen3::Eigen)
# target_include_directories(auto_calib PRIVATE ${PCL_INCLUDE_DIRS})
include_directories("./")
add_subdirectory(./auto_calib)

add_subdirectory(./c_plus_plus)

add_subdirectory(./thread)

add_subdirectory(./example)



