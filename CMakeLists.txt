cmake_minimum_required(VERSION 3.28)
project(arm_motion_control VERSION 0.1.0 DESCRIPTION "UR5e pick-and-place: kinematics to torques"
  LANGUAGES CXX)

# Tests, benchmarks and apps default to ON only when this is the top-level project, so another
# project (e.g. a backend) can add_subdirectory() this repo and get just the libraries.
option(AMC_BUILD_TESTS "Build the GoogleTest suites" ${PROJECT_IS_TOP_LEVEL})
option(AMC_BUILD_BENCHMARKS "Build benchmarks and acceptance runners" ${PROJECT_IS_TOP_LEVEL})
option(AMC_BUILD_APPS "Build apps (demo_view, ...)" ${PROJECT_IS_TOP_LEVEL})
option(AMC_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" ON)
set(AMC_SANITIZER "" CACHE STRING "Sanitizers: empty, address_undefined or thread")
set_property(CACHE AMC_SANITIZER PROPERTY STRINGS "" address_undefined thread)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Debug CACHE STRING "Build type" FORCE)
endif()

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
include(AmcCompileOptions)

find_package(Eigen3 3.4 REQUIRED NO_MODULE)
find_package(MuJoCo 4.1 REQUIRED)

# Where models and committed results live; compiled into the sim library and the test/bench tools.
set(AMC_MODELS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/models")
set(AMC_RESULTS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/docs/results")

add_subdirectory(src)

if(AMC_BUILD_TESTS OR AMC_BUILD_BENCHMARKS)
  add_subdirectory(tests/support)
endif()

if(AMC_BUILD_TESTS)
  enable_testing()
  find_package(GTest REQUIRED)
  add_subdirectory(tests)
endif()

if(AMC_BUILD_BENCHMARKS)
  find_package(benchmark REQUIRED)
  add_subdirectory(bench)
endif()

if(AMC_BUILD_APPS)
  add_subdirectory(apps)
endif()
