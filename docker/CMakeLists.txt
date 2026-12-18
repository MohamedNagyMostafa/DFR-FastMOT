# Headless DFR-FastMOT driver (replication helper). Build:
#   cmake -S docker -B build-headless && cmake --build build-headless
cmake_minimum_required(VERSION 3.16)
project(DFR_Headless)
set(CMAKE_CXX_STANDARD 11)
find_package(OpenCV 4.1 REQUIRED)
find_package(PCL 1.10 REQUIRED)
find_package(Eigen3 REQUIRED)
include_directories(${PCL_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIR} ${OpenCV_INCLUDE_DIRS})
link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})
list(REMOVE_ITEM PCL_LIBRARIES "vtkproj4")
set(SRC ${CMAKE_CURRENT_SOURCE_DIR}/../src)
add_executable(dfr_headless headless_main.cpp
    ${SRC}/memory_module/MemoryManagement.cpp
    ${SRC}/association_module/ObjectAssociation.cpp
    ${SRC}/tracking_module/KF_Tracking.cpp)
target_link_libraries(dfr_headless ${OpenCV_LIBS} ${PCL_LIBRARIES})
