cmake_minimum_required(VERSION 3.18)

# One CUDA toolkit for both nvcc and clangd (.clangd --cuda-path must match).
# Must be chosen before project() so the apt nvidia-cuda-toolkit (12.0) in
# /usr/bin/nvcc is not picked up from PATH.
set(MPPI_CUDA_TOOLKIT_ROOT /usr/local/cuda-12.8 CACHE PATH "CUDA toolkit used by nvcc and clangd")
if(NOT DEFINED CMAKE_CUDA_COMPILER)
  if(NOT EXISTS "${MPPI_CUDA_TOOLKIT_ROOT}/bin/nvcc")
    message(FATAL_ERROR "nvcc not found at ${MPPI_CUDA_TOOLKIT_ROOT}/bin/nvcc; "
      "install that toolkit or pass -DMPPI_CUDA_TOOLKIT_ROOT=<path> / -DCMAKE_CUDA_COMPILER=<nvcc>")
  endif()
  set(CMAKE_CUDA_COMPILER "${MPPI_CUDA_TOOLKIT_ROOT}/bin/nvcc")
endif()
set(CUDAToolkit_ROOT "${MPPI_CUDA_TOOLKIT_ROOT}")

# Jetson Orin (sm_87). Use the bare number, not sm_87.
if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES)
  set(CMAKE_CUDA_ARCHITECTURES 87 120)
endif()

project(mppi LANGUAGES CXX CUDA)

# MPPI-Generic defaults to C++11 on CUDA 12; pin the standard here so every
# configure (colcon, CMake Tools) matches and clangd sees the same -std.
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CUDA_STANDARD 20)
set(CMAKE_CUDA_STANDARD_REQUIRED ON)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Put flags inline in compile_commands.json (clangd cannot read nvcc @files).
set(CMAKE_CUDA_USE_RESPONSE_FILE_FOR_INCLUDES OFF)
set(CMAKE_CUDA_USE_RESPONSE_FILE_FOR_LIBRARIES OFF)
set(CMAKE_CUDA_USE_RESPONSE_FILE_FOR_OBJECTS OFF)

# Only the bare arch number goes here, never sm_87.
set(MPPI_CUDA_ARCH_LIST 87)
set(CMAKE_MODULE_PATH "${CMAKE_MODULE_PATH}" "${CMAKE_CURRENT_SOURCE_DIR}/MPPI-Generic/cmake")

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-Wall> $<$<COMPILE_LANGUAGE:CXX>:-Wextra>)
endif()

find_package(ament_cmake REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_subdirectory(${PROJECT_SOURCE_DIR}/MPPI-Generic)
include(MPPIGenericToolsConfig)

add_library(mppi_gpu STATIC src/mppi.cu)
target_link_libraries(mppi_gpu PUBLIC MPPI::MPPI)
set_target_properties(mppi_gpu PROPERTIES CUDA_SEPARABLE_COMPILATION ON POSITION_INDEPENDENT_CODE ON CUDA_RESOLVE_DEVICE_SYMBOLS ON)

# Treat MPPI-Generic/Eigen/cnpy headers as system so clang warnings
# inside third-party headers are not reported by clangd.
get_target_property(_mppi_inc MPPI::MPPI INTERFACE_INCLUDE_DIRECTORIES)
target_include_directories(mppi_gpu SYSTEM PRIVATE ${_mppi_inc})

add_executable(mppi_thread_node src/mppi_thread.cpp)
ament_target_dependencies(mppi_thread_node ackermann_msgs nav_msgs rclcpp sensor_msgs)

target_link_libraries(mppi_thread_node mppi_gpu)

install(TARGETS mppi_thread_node
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
