cmake_minimum_required(VERSION 3.2)

project(thread)

find_package(glog REQUIRED)


add_executable(cplusplus cplusplus.cpp)
target_link_libraries(cplusplus  glog::glog)

add_executable(memory_leak memory_leak.cpp)

add_executable(cpu_intensive cpu_intensive.cpp)
target_link_libraries(cpu_intensive pthread)

add_executable(use_timer use_timer.cpp)
target_link_libraries(use_timer glog::glog ${PCL_LIBRARIES})



