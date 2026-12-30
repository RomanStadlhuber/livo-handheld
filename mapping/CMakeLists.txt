cmake_minimum_required(VERSION 3.16.0)
project(mapping)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# NOTE: remove this to enable Open3D based visualization
# (should be disabled for the ROS node)
add_definitions(-DDISABLEVIZ)

# optional debug instrumentation (cluster/factor summaries, tracking counters)
# enable via: colcon build --cmake-args -DENABLE_DBG_CMP=ON
option(ENABLE_DBG_CMP "enable debug computations (summaries, tracking statistics)" OFF)
if(ENABLE_DBG_CMP)
  add_compile_definitions(ENABLE_DBG_CMP)
endif()

# benchmark-only code: run output directory, git build info, keyframe telemetry
# enable via: colcon build --cmake-args -DMAPPING_BENCHMARKING=ON
# NOTE: the option is cached, switch back with -DMAPPING_BENCHMARKING=OFF or use separate --build-base/--install-base
option(MAPPING_BENCHMARKING "build benchmarking support (run output directory, git build info, keyframe telemetry)" OFF)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(livox_ros_driver2 REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage REQUIRED)
find_package(OpenCV REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(GTSAM REQUIRED)
find_package(GTSAM_UNSTABLE REQUIRED)
list(APPEND CMAKE_PREFIX_PATH "/install/open3d-devel/lib/cmake")
find_package(Open3D REQUIRED)
find_package(open3d_conversions REQUIRED) # for converting to ROS PointCloud2
find_package(config_utilities REQUIRED)
set(TBB_DIR "/usr/lib/x86_64-linux-gnu/cmake/TBB" CACHE PATH "" FORCE)
find_package(TBB REQUIRED CONFIG)
# only the OpenMP runtime is linked (thread control around Open3D calls),
# the OpenMP compile flags would also parallelize Eigen and change the results
find_package(OpenMP REQUIRED)


# set(CMAKE_BUILD_TYPE Release)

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

add_library(mapping
  src/mapping/factors/PointToPlaneFactor.cpp
  src/mapping/Visualization.cpp
  src/mapping/MappingSystem.cpp
  # common logic state
  src/mapping/Buffers.cpp
  src/mapping/States.cpp
  # frontends
  src/mapping/frontend/ImuFrontend.cpp
  src/mapping/frontend/LidarFrontend.cpp
  src/mapping/frontend/CameraFrontend.cpp
  src/mapping/frontend/ScanToMapFrontend.cpp
  # backend
  src/mapping/backend/FeatureManager.cpp
  src/mapping/backend/Smoother.cpp
  src/mapping/BundleAdjustment.cpp
)

if(MAPPING_BENCHMARKING)
  target_sources(mapping PRIVATE
    src/mapping/benchmarking/TrajectoryRecorder.cpp
    src/mapping/benchmarking/RunOutput.cpp
    src/mapping/benchmarking/BuildInfo.cpp
    src/mapping/benchmarking/Format.cpp
    src/mapping/benchmarking/KeyframeTelemetry.cpp
    src/mapping/benchmarking/TelemetryRecorder.cpp
    src/mapping/benchmarking/Instrumentation.cpp
    src/mapping/benchmarking/KeyframeProbe.cpp
    src/mapping/benchmarking/LinearSystemExport.cpp
  )
  target_compile_definitions(mapping PUBLIC MAPPING_BENCHMARKING)

  # libnpy v1.1.0, header-only without a CMakeLists.txt, only LinearSystemExport.cpp includes it
  # NOTE: the first configure needs network access
  include(FetchContent)
  FetchContent_Declare(libnpy
    GIT_REPOSITORY https://github.com/llohse/libnpy.git
    GIT_TAG 75a8c032c1dcc97280fcc5509f8b9e289793f3d6
  )
  FetchContent_MakeAvailable(libnpy)
  target_include_directories(mapping SYSTEM PRIVATE ${libnpy_SOURCE_DIR}/include)

  # regenerate the git info header on every build (no OUTPUT, so the target always runs),
  # git is deliberately not run at configure time as that step is cached
  set(MAPPING_BUILD_INFO_DIR ${CMAKE_CURRENT_BINARY_DIR}/generated)
  add_custom_target(mapping_build_info
    COMMAND ${CMAKE_COMMAND}
      -DSOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}
      -DOUTPUT=${MAPPING_BUILD_INFO_DIR}/mapping/build_info.hpp
      -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/build_info.cmake
    BYPRODUCTS ${MAPPING_BUILD_INFO_DIR}/mapping/build_info.hpp
    COMMENT "Generating git build info"
    VERBATIM
  )
  add_dependencies(mapping mapping_build_info)
  # only BuildInfo.cpp includes the generated header
  set_source_files_properties(src/mapping/benchmarking/BuildInfo.cpp PROPERTIES
    INCLUDE_DIRECTORIES ${MAPPING_BUILD_INFO_DIR}
    COMPILE_DEFINITIONS "MAPPING_BUILD_TYPE=\"${CMAKE_BUILD_TYPE}\""
  )
endif()

target_include_directories(mapping PUBLIC include)

target_link_libraries(mapping
  Eigen3::Eigen
  ${OpenCV_LIBS}
  Open3D::Open3D
  gtsam
  gtsam_unstable
  TBB::tbb
  ${OpenMP_gomp_LIBRARY}
  config_utilities::config_utilities
)

add_executable(mapper src/mapper_node.cpp)
ament_target_dependencies(mapper 
  rclcpp std_msgs geometry_msgs sensor_msgs
  livox_ros_driver2 rosbag2_cpp rosbag2_storage
  tf2 tf2_ros nav_msgs open3d_conversions
  cv_bridge visualization_msgs
)
target_link_libraries(mapper mapping)

install(TARGETS
  mapper
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

# --- Documentation ---
find_package(Doxygen)
if(DOXYGEN_FOUND)
  include(FetchContent)
  FetchContent_Declare(doxygen-awesome-css
    URL https://github.com/jothepro/doxygen-awesome-css/archive/refs/heads/main.zip
  )
  FetchContent_MakeAvailable(doxygen-awesome-css)
  FetchContent_GetProperties(doxygen-awesome-css SOURCE_DIR AWESOME_CSS_DIR)

  set(DOXYFILE_IN ${CMAKE_CURRENT_SOURCE_DIR}/docs/Doxyfile.in)
  set(DOXYFILE_OUT ${CMAKE_CURRENT_BINARY_DIR}/Doxyfile)
  configure_file(${DOXYFILE_IN} ${DOXYFILE_OUT} @ONLY)

  add_custom_target(docs
    COMMAND ${DOXYGEN_EXECUTABLE} ${DOXYFILE_OUT}
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    COMMENT "Generating documentation with Doxygen"
  )
endif()

ament_package()
