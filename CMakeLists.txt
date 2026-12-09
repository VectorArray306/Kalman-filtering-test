cmake_minimum_required(VERSION 3.16)
project(ekf_sensor_fusion LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

include(FetchContent)
FetchContent_Declare(
    Eigen3
    URL https://gitlab.com/libeigen/eigen/-/archive/3.4.0/eigen-3.4.0.tar.gz
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
)

set(EIGEN_BUILD_DOC OFF CACHE BOOL "" FORCE)
set(BUILD_TESTING OFF CACHE BOOL "" FORCE)
set(EIGEN_BUILD_TESTING OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(Eigen3)

add_executable(ekf_fusion
    src/main.cpp
        src/KITTI_parser.cpp
    src/phone_gps.cpp
    src/ekf.cpp
)
target_include_directories(ekf_fusion PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(ekf_fusion PRIVATE Eigen3::Eigen)
