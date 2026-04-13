
cmake_minimum_required(VERSION 3.2)
project(mutex)

set(CMAKE_BUILD_TYPE  "Debug")
add_executable(mutex mutex.cpp)
target_link_libraries(mutex glog::glog ${PCL_LIBRARIES})
target_link_libraries(mutex Eigen3::Eigen)
target_include_directories(mutex PRIVATE ${PCL_INCLUDE_DIRS})


set(CMAKE_BUILD_TYPE  "Debug")
add_executable(condition condition.cpp)
target_link_libraries(condition glog::glog ${PCL_LIBRARIES})
target_link_libraries(condition Eigen3::Eigen)
target_include_directories(condition PRIVATE ${PCL_INCLUDE_DIRS})


set(CMAKE_BUILD_TYPE  "Debug")
add_executable(map_write map_write.cpp)
target_link_libraries(map_write glog::glog ${PCL_LIBRARIES})
target_link_libraries(map_write Eigen3::Eigen)
target_include_directories(map_write PRIVATE ${PCL_INCLUDE_DIRS})

set(CMAKE_BUILD_TYPE  "Debug")
add_executable(map_read map_read.cpp)
target_link_libraries(map_read glog::glog ${PCL_LIBRARIES})
target_link_libraries(map_read Eigen3::Eigen)
target_include_directories(map_read PRIVATE ${PCL_INCLUDE_DIRS})

set(CMAKE_BUILD_TYPE  "Debug")
add_executable(signal signal.cpp)
target_link_libraries(signal glog::glog ${PCL_LIBRARIES})
target_link_libraries(signal Eigen3::Eigen)
target_include_directories(signal PRIVATE ${PCL_INCLUDE_DIRS})

set(CMAKE_BUILD_TYPE  "Debug")
add_executable(function_ptr function_ptr.cpp)
target_link_libraries(function_ptr glog::glog ${PCL_LIBRARIES})
target_link_libraries(function_ptr Eigen3::Eigen)
target_include_directories(function_ptr PRIVATE ${PCL_INCLUDE_DIRS})

set(CMAKE_BUILD_TYPE  "Debug")
add_executable(deep_copy deep_copy.cpp)
target_link_libraries(deep_copy glog::glog ${PCL_LIBRARIES})
target_link_libraries(deep_copy Eigen3::Eigen)
target_include_directories(deep_copy PRIVATE ${PCL_INCLUDE_DIRS})


set(CMAKE_BUILD_TYPE  "Debug")
add_executable(singleton singleton.cpp)
target_link_libraries(singleton glog::glog ${PCL_LIBRARIES})
target_link_libraries(singleton Eigen3::Eigen)
target_include_directories(singleton PRIVATE ${PCL_INCLUDE_DIRS})

set(CMAKE_BUILD_TYPE  "Debug")
add_executable(polymorphism polymorphism.cpp)
target_link_libraries(polymorphism glog::glog ${PCL_LIBRARIES})
target_link_libraries(polymorphism Eigen3::Eigen)
target_include_directories(polymorphism PRIVATE ${PCL_INCLUDE_DIRS})

set(CMAKE_BUILD_TYPE  "Debug")
add_executable(dynamic_cast dynamic_cast.cpp)
target_link_libraries(dynamic_cast glog::glog ${PCL_LIBRARIES})
target_link_libraries(dynamic_cast Eigen3::Eigen)
target_include_directories(dynamic_cast PRIVATE ${PCL_INCLUDE_DIRS})

set(CMAKE_BUILD_TYPE  "Debug")
add_executable(operator operator.cpp)
target_link_libraries(operator glog::glog ${PCL_LIBRARIES})
target_link_libraries(operator Eigen3::Eigen)
target_include_directories(operator PRIVATE ${PCL_INCLUDE_DIRS})

set(CMAKE_BUILD_TYPE  "Debug")
add_executable(function_temple function_temple.cpp)
target_link_libraries(function_temple glog::glog ${PCL_LIBRARIES})
target_link_libraries(function_temple Eigen3::Eigen)
target_include_directories(function_temple PRIVATE ${PCL_INCLUDE_DIRS})


set(CMAKE_BUILD_TYPE  "Debug")
add_executable(class_temple class_temple.cpp)
target_link_libraries(class_temple glog::glog ${PCL_LIBRARIES})
target_link_libraries(class_temple Eigen3::Eigen)
target_include_directories(class_temple PRIVATE ${PCL_INCLUDE_DIRS})


set(CMAKE_BUILD_TYPE  "Debug")
add_executable(thread_test thread_test.cpp)
target_link_libraries(thread_test glog::glog ${PCL_LIBRARIES})
target_link_libraries(thread_test Eigen3::Eigen)
target_include_directories(thread_test PRIVATE ${PCL_INCLUDE_DIRS})