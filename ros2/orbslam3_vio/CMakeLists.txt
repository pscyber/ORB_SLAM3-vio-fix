cmake_minimum_required(VERSION 3.10)
project(orbslam3_vio)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Where the ORB-SLAM3 checkout / build lives (can be overridden on the CLI)
set(ORB_SLAM3_ROOT "/home/ps/SLAM/ORB_SLAM3-master" CACHE PATH "ORB-SLAM3 source/build tree")
set(LOCAL_DEPS "/home/ps/SLAM/local_deps" CACHE PATH "prefix holding GLFW + Pangolin")

list(APPEND CMAKE_PREFIX_PATH "${LOCAL_DEPS}")

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(livox_interfaces REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Pangolin REQUIRED)

include_directories(
  ${ORB_SLAM3_ROOT}
  ${ORB_SLAM3_ROOT}/include
  ${ORB_SLAM3_ROOT}/include/CameraModels
  ${EIGEN3_INCLUDE_DIR}
  ${Pangolin_INCLUDE_DIRS}
)

add_executable(orbslam3_vio_node src/orbslam3_vio_node.cpp)

# ORB-SLAM3 headers rely on the legacy OpenCV C API (see OpenCV4Compat.h)
#
# -march=native must match the ORB_SLAM3 core library build: its CMakeLists sets
# CMAKE_CXX_FLAGS_RELEASE "-march=native", which enables AVX and therefore makes
# EIGEN_MAX_ALIGN_BYTES 32. Eigen sizes and aligns fixed-size vectorisable types
# (Eigen::Matrix<double,6,6> lives inside LidarMap::AlignResult) by that constant,
# so a node built without the flag (16) disagrees with the library on the struct
# layout/alignment and the library's aligned stores fault with SIGSEGV inside
# LidarMap::align. Calls made *inside* the library are unaffected, which is why
# this only shows up for node-side use of LidarMap.
target_compile_options(orbslam3_vio_node PRIVATE
  -march=native
  -include "${ORB_SLAM3_ROOT}/include/OpenCV4Compat.h")

target_link_libraries(orbslam3_vio_node
  ${ORB_SLAM3_ROOT}/lib/libORB_SLAM3.so
  ${ORB_SLAM3_ROOT}/Thirdparty/DBoW2/lib/libDBoW2.so
  ${ORB_SLAM3_ROOT}/Thirdparty/g2o/lib/libg2o.so
  ${Pangolin_LIBRARIES}
  ${OpenCV_LIBS}
  cv_bridge::cv_bridge
  tf2_ros::tf2_ros
  boost_serialization
  crypto
)

ament_target_dependencies(orbslam3_vio_node
  rclcpp sensor_msgs nav_msgs geometry_msgs std_msgs livox_interfaces)

# let the installed binary find libORB_SLAM3 / libDBoW2 / libg2o / libpangolin
set(_orbslam3_rpath
  "${ORB_SLAM3_ROOT}/lib"
  "${ORB_SLAM3_ROOT}/Thirdparty/DBoW2/lib"
  "${ORB_SLAM3_ROOT}/Thirdparty/g2o/lib"
  "${LOCAL_DEPS}/lib")
set_target_properties(orbslam3_vio_node PROPERTIES
  INSTALL_RPATH "${_orbslam3_rpath}"
  BUILD_RPATH "${_orbslam3_rpath}")

install(TARGETS orbslam3_vio_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_package()
