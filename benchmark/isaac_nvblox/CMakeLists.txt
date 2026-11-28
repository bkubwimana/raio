cmake_minimum_required(VERSION 3.22)
project(raio_nvblox LANGUAGES CXX)

find_package(CUDAToolkit REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(glog REQUIRED)
find_package(gflags REQUIRED)
find_library(NVBLOX_ROS_LIBRARY nvblox_ros_lib HINTS "/opt/ros/$ENV{ROS_DISTRO}/lib" REQUIRED)
set(NVBLOX_CORE "" CACHE PATH "Nvblox source directory matching the Isaac ROS package")
if(NOT EXISTS "${NVBLOX_CORE}/executables/include/nvblox/fuser/fuser.h")
    message(FATAL_ERROR "Set NVBLOX_CORE to the matching Nvblox source directory")
endif()

add_library(raio_nvblox SHARED mapper.cpp)
target_compile_features(raio_nvblox PRIVATE cxx_std_17)
target_include_directories(raio_nvblox PRIVATE
    ${CUDAToolkit_INCLUDE_DIRS}/cccl
    "${NVBLOX_CORE}/nvblox/include"
    "${NVBLOX_CORE}/nvblox/datasets/include"
    "${NVBLOX_CORE}/executables/include")
target_link_libraries(raio_nvblox PRIVATE CUDA::cudart Eigen3::Eigen glog::glog gflags
    "${NVBLOX_ROS_LIBRARY}")
