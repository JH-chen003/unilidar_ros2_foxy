cmake_minimum_required(VERSION 3.10)
project(unitree_lidar_ros2)
## BEGIN: UniLidar SDK header-only fallback (auto-injected)
if(NOT TARGET unitree_lidar_sdk)
  add_library(unitree_lidar_sdk INTERFACE)
endif()
if(NOT TARGET unitree_lidar_sdk_pcl)
  add_library(unitree_lidar_sdk_pcl INTERFACE)
endif()
if(DEFINED ENV{UNILIDAR_SDK_DIR})
  target_include_directories(unitree_lidar_sdk INTERFACE $ENV{UNILIDAR_SDK_DIR}/include)
  target_include_directories(unitree_lidar_sdk_pcl INTERFACE $ENV{UNILIDAR_SDK_DIR}/include)
endif()
## END: UniLidar SDK header-only fallback

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters segmentation search io)
find_package(geometry_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(Eigen3 REQUIRED)  # ★ 這行是關鍵：補上 Eigen3

# === Unitree SDK（如沒有可無視） ===
set(UNILIDAR_SDK_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../../unitree_lidar_sdk)
set(ARCH_DIR ${CMAKE_SYSTEM_PROCESSOR})
set(_CANDIDATES ${ARCH_DIR} arm64 aarch64 amd64 x86_64)
set(_SDK_LIB_DIR "")
foreach(_d IN LISTS _CANDIDATES)
  if(EXISTS ${UNILIDAR_SDK_DIR}/lib/${_d}/libunitree_lidar_sdk.a)
    set(_SDK_LIB_DIR ${UNILIDAR_SDK_DIR}/lib/${_d})
    break()
  endif()
endforeach()

include_directories(
  ${PCL_INCLUDE_DIRS}
  ${UNILIDAR_SDK_DIR}/include
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

link_directories(
  ${PCL_LIBRARY_DIRS}
  ${_SDK_LIB_DIR}
)

add_definitions(${PCL_DEFINITIONS})

# === Driver（有檔才編） ===
if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/src/unitree_lidar_ros2_node.cpp)
  add_executable(unitree_lidar_ros2_node src/unitree_lidar_ros2_node.cpp)
  target_link_libraries(unitree_lidar_ros2_node ${PCL_LIBRARIES} unitree_lidar_sdk)
  ament_target_dependencies(unitree_lidar_ros2_node rclcpp sensor_msgs pcl_conversions)
  install(TARGETS unitree_lidar_ros2_node DESTINATION lib/${PROJECT_NAME})
endif()

# === Cloud Filter ===
add_executable(cloud_filter_node src/cloud_filter_node.cpp)
target_link_libraries(cloud_filter_node
  ${PCL_LIBRARIES}
  Eigen3::Eigen                 # ★ 把 Eigen target 連進來
)
ament_target_dependencies(cloud_filter_node
  rclcpp sensor_msgs pcl_conversions geometry_msgs tf2_eigen
)
install(TARGETS cloud_filter_node DESTINATION lib/${PROJECT_NAME})

# === 安裝 RViz 與 Launch ===
install(DIRECTORY rviz DESTINATION share/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
