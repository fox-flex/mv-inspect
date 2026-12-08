cmake_minimum_required(VERSION 3.20)
project(mv_inspect CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(Ceres REQUIRED)
find_package(GTest REQUIRED)

add_library(mv_inspect src/bundle.cpp)
target_include_directories(mv_inspect PUBLIC src)
target_compile_options(mv_inspect PRIVATE -Wall -Wextra)
target_link_libraries(mv_inspect PUBLIC Ceres::ceres)

enable_testing()
add_executable(tests tests/test_bundle.cpp)
target_link_libraries(tests mv_inspect GTest::gtest_main)
add_test(NAME tests COMMAND tests)
