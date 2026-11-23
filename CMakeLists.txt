cmake_minimum_required(VERSION 3.24)
cmake_policy(SET CMP0135 NEW)
project(swarmloc LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

option(SWARMLOC_SANITIZE "Build with AddressSanitizer and UBSan" OFF)
option(SWARMLOC_TESTS "Build unit tests" ON)

include(FetchContent)

# Eigen: use a system install if there is one, otherwise download the headers.
find_package(Eigen3 3.4 QUIET NO_MODULE)
if(NOT TARGET Eigen3::Eigen)
  FetchContent_Declare(eigen_src
    URL https://gitlab.com/libeigen/eigen/-/archive/3.4.0/eigen-3.4.0.tar.gz
    URL_HASH SHA256=8586084f71f9bde545ee7fa6d00288b264a2b7ac3607b974e54d13e7162c1c72
    SOURCE_SUBDIR do-not-configure)
  FetchContent_MakeAvailable(eigen_src)
  add_library(eigen_headers INTERFACE)
  target_include_directories(eigen_headers SYSTEM INTERFACE ${eigen_src_SOURCE_DIR})
  add_library(Eigen3::Eigen ALIAS eigen_headers)
endif()

add_library(swarmloc
  src/chi2.cpp
  src/config.cpp
  src/fusion.cpp
  src/ekf.cpp
  src/detector.cpp
  src/avoidance.cpp
  src/trajectory.cpp
  src/sim.cpp
  src/experiment.cpp)
target_include_directories(swarmloc PUBLIC include)
target_link_libraries(swarmloc PUBLIC Eigen3::Eigen)
# No FMA contraction: keeps results closer across compilers and CPUs.
target_compile_options(swarmloc PUBLIC -Wall -Wextra -Werror -ffp-contract=off)
# GCC 13+ at -O3 reports -Warray-bounds / -Wstringop-overflow inside Eigen's
# vectorised fixed-size kernels (a known false positive on Eigen 3.4 headers).
# Only those two are relaxed, only on GCC; everything else stays an error.
target_compile_options(swarmloc PUBLIC
  $<$<CXX_COMPILER_ID:GNU>:-Wno-array-bounds -Wno-stringop-overflow>)
if(SWARMLOC_SANITIZE)
  target_compile_options(swarmloc PUBLIC -fsanitize=address,undefined -fno-omit-frame-pointer
                                         -fno-sanitize-recover=undefined)
  target_link_options(swarmloc PUBLIC -fsanitize=address,undefined)
endif()

find_package(Threads REQUIRED)
target_link_libraries(swarmloc PUBLIC Threads::Threads)

add_executable(sweep apps/sweep.cpp)
target_link_libraries(sweep PRIVATE swarmloc)
add_executable(simulate apps/simulate.cpp)
target_link_libraries(simulate PRIVATE swarmloc)
add_executable(bench apps/bench.cpp)
target_link_libraries(bench PRIVATE swarmloc)

if(SWARMLOC_TESTS)
  FetchContent_Declare(Catch2
    URL https://github.com/catchorg/Catch2/archive/refs/tags/v3.7.1.tar.gz)
  FetchContent_MakeAvailable(Catch2)
  enable_testing()
  add_executable(unit_tests
    tests/test_chi2.cpp
    tests/test_ekf.cpp
    tests/test_fusion.cpp
    tests/test_detector.cpp
    tests/test_avoidance.cpp
    tests/test_sim.cpp)
  target_link_libraries(unit_tests PRIVATE swarmloc Catch2::Catch2WithMain)
  add_test(NAME unit_tests COMMAND unit_tests)
endif()
