cmake_minimum_required(VERSION 3.8)
project(mppi LANGUAGES CXX CUDA)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(CMAKE_CUDA_USE_RESPONSE_FILE_FOR_INCLUDES OFF)
set(CMAKE_CUDA_USE_RESPONSE_FILE_FOR_LIBRARIES OFF)
set(CMAKE_CUDA_USE_RESPONSE_FILE_FOR_OBJECTS OFF)

# Lacking support for 50 series gpus (120) since the docker container isn't install the proper version of cuda with nvcc
# Only add the archecture number into the field not the full prefixed code like sm_87 since that will cause issues during compliation
set(MPPI_CUDA_ARCH_LIST 87)
set(CMAKE_MODULE_PATH "${CMAKE_MODULE_PATH}" "${CMAKE_CURRENT_SOURCE_DIR}/MPPI-Generic/cmake")

enable_language(CUDA)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)

add_subdirectory(${PROJECT_SOURCE_DIR}/MPPI-Generic)
include(MPPIGenericToolsConfig)

add_executable(mppi_node src/mppi.cu)
target_link_libraries(mppi_node MPPI::MPPI)

set_target_properties(mppi_node PROPERTIES CUDA_SEPARABLE_COMPILATION ON)

ament_target_dependencies(mppi_node
  ackermann_msgs
  nav_msgs
  rclcpp
)

install(TARGETS mppi_node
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
