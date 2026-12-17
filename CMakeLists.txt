cmake_minimum_required(VERSION 3.20)
project(mv_inspect CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(Ceres REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)
find_package(GTest REQUIRED)

# ICP from surface-align. Only its registration code is compiled, not the whole project.
include(FetchContent)
FetchContent_Declare(surface_align
  GIT_REPOSITORY https://github.com/fox-flex/surface-align.git
  GIT_TAG e1b3e80e8a9c6b0ee9787754d49e400f13f2275e
  SOURCE_SUBDIR none)
FetchContent_MakeAvailable(surface_align)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(nanoflann REQUIRED)
find_package(TBB REQUIRED)
add_library(surface_align STATIC ${surface_align_SOURCE_DIR}/src/cloud.cpp ${surface_align_SOURCE_DIR}/src/icp.cpp)
target_include_directories(surface_align SYSTEM PUBLIC ${surface_align_SOURCE_DIR}/src)
target_link_libraries(surface_align PUBLIC Eigen3::Eigen nanoflann::nanoflann TBB::tbb)

add_library(mv_inspect src/rig.cpp src/bundle.cpp src/measure.cpp src/stereo.cpp src/align.cpp src/features.cpp src/outline.cpp src/edges.cpp)
target_include_directories(mv_inspect PUBLIC src)
target_include_directories(mv_inspect SYSTEM PUBLIC ${OpenCV_INCLUDE_DIRS})
target_compile_options(mv_inspect PRIVATE -Wall -Wextra)
target_link_libraries(mv_inspect PUBLIC Ceres::ceres nlohmann_json::nlohmann_json ${OpenCV_LIBS} surface_align)

add_executable(calibrate apps/calibrate.cpp)
target_link_libraries(calibrate mv_inspect)
add_executable(dense apps/dense.cpp)
target_link_libraries(dense mv_inspect)
add_executable(dense_dtu apps/dense_dtu.cpp)
target_link_libraries(dense_dtu mv_inspect)
add_executable(align apps/align.cpp)
target_link_libraries(align mv_inspect)
add_executable(measure apps/measure.cpp)
target_link_libraries(measure mv_inspect)

enable_testing()
add_executable(tests tests/test_bundle.cpp tests/test_measure.cpp tests/test_stereo.cpp tests/test_align.cpp tests/test_features.cpp tests/test_outline.cpp tests/test_edges.cpp)
target_link_libraries(tests mv_inspect GTest::gtest_main)
add_test(NAME tests COMMAND tests)
