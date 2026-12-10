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

add_library(mv_inspect src/rig.cpp src/bundle.cpp src/measure.cpp src/stereo.cpp)
target_include_directories(mv_inspect PUBLIC src)
target_include_directories(mv_inspect SYSTEM PUBLIC ${OpenCV_INCLUDE_DIRS})
target_compile_options(mv_inspect PRIVATE -Wall -Wextra)
target_link_libraries(mv_inspect PUBLIC Ceres::ceres nlohmann_json::nlohmann_json ${OpenCV_LIBS})

add_executable(calibrate apps/calibrate.cpp)
target_link_libraries(calibrate mv_inspect)
add_executable(dense apps/dense.cpp)
target_link_libraries(dense mv_inspect)

enable_testing()
add_executable(tests tests/test_bundle.cpp tests/test_measure.cpp tests/test_stereo.cpp)
target_link_libraries(tests mv_inspect GTest::gtest_main)
add_test(NAME tests COMMAND tests)
