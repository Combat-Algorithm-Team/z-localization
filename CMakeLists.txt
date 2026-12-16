cmake_minimum_required(VERSION 3.16)
project(zlio VERSION 0.4.0 LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(yaml-cpp REQUIRED)
find_package(Threads REQUIRED)
find_package(OpenMP REQUIRED COMPONENTS CXX)
find_path(NANOFLANN_INCLUDE_DIR nanoflann.hpp REQUIRED)
find_package(TBB REQUIRED COMPONENTS tbb)
find_package(PCL REQUIRED COMPONENTS common io kdtree filters)
find_package(GTSAM 4.2 CONFIG REQUIRED)
if(GTSAM_VERSION VERSION_GREATER_EQUAL 4.3)
    message(FATAL_ERROR "Use GTSAM 4.2.x from the combat27 Humble image")
endif()
set(common_ros rclcpp std_msgs std_srvs geometry_msgs nav_msgs sensor_msgs tf2_ros)
foreach(dep IN ITEMS ${common_ros} builtin_interfaces livox_ros_driver2 tf2 tf2_eigen
                     visualization_msgs pcl_conversions message_filters)
    find_package(${dep} REQUIRED)
endforeach()

# rosidl owns the target named zlio. The estimator is deliberately zlio_core.
rosidl_generate_interfaces(${PROJECT_NAME}
    "msg/FrontendFrame.msg" "msg/FrontendOdometry.msg" "msg/FrontendSession.msg"
    "srv/ResetFrontend.srv"
    DEPENDENCIES builtin_interfaces geometry_msgs nav_msgs sensor_msgs)
rosidl_get_typesupport_target(zlio_types ${PROJECT_NAME} rosidl_typesupport_cpp)
ament_export_dependencies(rosidl_default_runtime)

add_library(zlio_core
    src/frontend/src/duet_filter.cpp
    src/frontend/src/duet_runtime.cpp
    src/frontend/src/config.cpp
    src/frontend/src/execution.cpp
    src/frontend/src/fixed_lag.cpp
    src/frontend/src/filter.cpp
    src/frontend/src/geometry.cpp
    src/frontend/src/inertial.cpp
    src/frontend/src/initialization.cpp
    src/frontend/src/input.cpp
    src/frontend/src/map.cpp
    src/frontend/src/observation.cpp
    src/frontend/src/odometry.cpp
    src/frontend/src/plane.cpp
    src/frontend/src/prediction.cpp
    src/frontend/src/preintegration.cpp
    src/frontend/src/registration.cpp
    src/frontend/src/sampling.cpp
    src/frontend/src/state.cpp
    src/frontend/src/trajectory.cpp
    src/frontend/src/uncertainty.cpp
    src/frontend/src/window.cpp
)
target_include_directories(zlio_core
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
    PRIVATE ${NANOFLANN_INCLUDE_DIR}
)
target_compile_features(zlio_core PUBLIC cxx_std_17)
target_link_libraries(zlio_core PUBLIC Eigen3::Eigen PRIVATE yaml-cpp Threads::Threads OpenMP::OpenMP_CXX)

add_executable(zlio_node src/frontend/apps/main.cpp src/frontend/apps/node.cpp
    src/frontend/apps/smoother.cpp src/frontend/apps/input.cpp src/frontend/apps/ros.cpp)
target_link_libraries(zlio_node zlio_core Threads::Threads "${zlio_types}")
ament_target_dependencies(zlio_node ${common_ros} livox_ros_driver2)
add_executable(zlio_visualizer src/frontend/apps/visualization.cpp)
target_include_directories(zlio_visualizer PRIVATE include)
target_link_libraries(zlio_visualizer Eigen3::Eigen "${zlio_types}")
ament_target_dependencies(zlio_visualizer rclcpp sensor_msgs nav_msgs geometry_msgs)
add_executable(livox_dual_adapter src/common/adapter.cpp)
ament_target_dependencies(livox_dual_adapter rclcpp sensor_msgs livox_ros_driver2)
install(TARGETS zlio_core LIBRARY DESTINATION lib ARCHIVE DESTINATION lib)
install(TARGETS zlio_node zlio_visualizer livox_dual_adapter DESTINATION lib/${PROJECT_NAME})

add_library(backend_core STATIC
    src/backend/src/uwb_alignment.cpp
    src/backend/src/body.cpp
    src/backend/src/map_bundle.cpp
    src/backend/src/graph_calibration.cpp
    src/backend/src/pose_conditioning.cpp
    src/backend/src/config.cpp
    src/backend/src/loop_consistency.cpp
    src/backend/src/adaptive.cpp
    src/backend/src/reference_index.cpp
    src/backend/src/shadow_matcher.cpp
    src/backend/src/startup_alignment.cpp
    src/backend/src/startup_session.cpp
    src/backend/src/localization.cpp
    src/backend/src/covariance.cpp
    src/backend/src/directory.cpp
    src/backend/src/measurement.cpp
    src/backend/src/sampling.cpp
    src/backend/src/descriptor.cpp
    src/backend/src/graph_estimates.cpp
    src/backend/src/uwb_alignment_solver.cpp
    src/backend/src/frame_history.cpp
    src/backend/src/uwb_fusion.cpp
    src/backend/src/gprobe/descriptor.cpp
    src/backend/src/gprobe/geometry.cpp
    src/backend/src/gprobe/retrieval.cpp
    src/backend/src/gprobe/storage.cpp
    src/backend/src/pose_graph.cpp
    src/backend/src/relocalization_hypotheses.cpp
    src/backend/src/graph_innovation.cpp
    src/backend/src/logger.cpp
    src/backend/src/loop.cpp
    src/backend/src/keyframe_map.cpp
    src/backend/src/recovery_matcher.cpp
    src/backend/src/graph_noise.cpp
    src/backend/src/observation.cpp
    src/backend/src/pose_output.cpp
    src/backend/src/graph_pose.cpp
    src/backend/src/localization_output.cpp
    src/backend/src/registration_quality.cpp
    src/backend/src/localization_recovery.cpp
    src/backend/src/registration.cpp
    src/backend/src/reset_coordinator.cpp
    src/backend/src/scan_context/descriptor.cpp
    src/backend/src/scan_context/storage.cpp
    src/backend/src/relocalization.cpp
    src/backend/src/registration_solver.cpp
    src/backend/src/localization_state.cpp
    src/backend/src/cloud_storage.cpp
    src/backend/src/target_cache.cpp
    src/backend/src/uwb_timing.cpp
    src/backend/src/tracking_matcher.cpp
    src/backend/src/localization_trajectory.cpp
    src/backend/src/graph_uwb.cpp
    src/backend/src/relocalization_verification.cpp
)
target_include_directories(backend_core
    PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include ${PCL_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIR}
    PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src/backend/src ${NANOFLANN_INCLUDE_DIR})
target_link_libraries(backend_core PUBLIC ${PCL_LIBRARIES} gtsam Threads::Threads
    TBB::tbb OpenMP::OpenMP_CXX)
# Linux 核心消费者优先使用构建选中的库，避免同 SONAME 的其他版本覆盖。
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    target_link_options(backend_core INTERFACE "LINKER:--disable-new-dtags")
endif()
# ROS 节点只负责消息、参数、服务与发布适配。
add_executable(backend_node
    src/backend/apps/fusion_parameters.cpp
    src/backend/apps/node_input.cpp
    src/backend/apps/node_map.cpp
    src/backend/apps/main.cpp
    src/backend/apps/frontend_connection.cpp
    src/backend/apps/frontend_session.cpp
    src/backend/apps/ros.cpp
    src/backend/apps/publisher.cpp
    src/backend/apps/publisher_state.cpp
    src/backend/apps/publisher_view.cpp
    src/backend/apps/publisher_legacy.cpp
    src/backend/apps/node.cpp
    src/backend/apps/parameters.cpp
    src/backend/apps/node_setup.cpp
)
target_include_directories(backend_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src/backend)
ament_target_dependencies(backend_node ${common_ros} visualization_msgs tf2 pcl_conversions message_filters)
target_link_libraries(backend_node backend_core "${zlio_types}")
set_target_properties(backend_node PROPERTIES
    BUILD_RPATH "$<TARGET_FILE_DIR:gtsam>"
    INSTALL_RPATH "$<TARGET_FILE_DIR:gtsam>")
# 地图与标定工具保留稳定的命令名称。
add_library(backend_tool_bundle STATIC src/backend/tools/bundle.cpp)
target_include_directories(backend_tool_bundle PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src/backend/tools)
target_link_libraries(backend_tool_bundle PUBLIC backend_core)
add_executable(build_pcd_map_bundle src/backend/tools/build.cpp src/backend/tools/generate.cpp)
add_executable(filter_map_bundle src/backend/tools/filter.cpp)
add_executable(transform_map_bundle src/backend/tools/transform.cpp src/backend/tools/alignment.cpp)
add_executable(rebuild_scan_context_descriptors src/backend/tools/describe.cpp)
add_executable(body_calibration_node src/backend/tools/calibrate.cpp src/backend/tools/body_calibration.cpp)
set(BACKEND_TOOLS build_pcd_map_bundle filter_map_bundle transform_map_bundle
                  rebuild_scan_context_descriptors body_calibration_node)
# 离线清理只属于工具；核心库和节点不链接这一实现。
add_library(backend_map_cleanup STATIC src/backend/tools/cleanup/pipeline.cpp src/backend/tools/cleanup/visibility.cpp)
target_include_directories(backend_map_cleanup
    PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src/backend/tools PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src/backend/src)
target_link_libraries(backend_map_cleanup PUBLIC backend_core)
add_executable(clean_map_bundle src/backend/tools/cleanup.cpp)
target_link_libraries(clean_map_bundle backend_map_cleanup)
foreach(tool build_pcd_map_bundle filter_map_bundle transform_map_bundle clean_map_bundle)
    target_link_libraries(${tool} backend_tool_bundle)
endforeach()
list(APPEND BACKEND_TOOLS clean_map_bundle)
foreach(tool IN LISTS BACKEND_TOOLS)
    target_include_directories(${tool} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src/backend/src ${CMAKE_CURRENT_SOURCE_DIR}/src/backend)
    target_link_libraries(${tool} backend_core)
endforeach()
ament_target_dependencies(body_calibration_node rclcpp geometry_msgs nav_msgs tf2 tf2_ros tf2_eigen)
install(TARGETS backend_node ${BACKEND_TOOLS}
    RUNTIME DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config rviz DESTINATION share/${PROJECT_NAME}
    PATTERN "__pycache__" EXCLUDE PATTERN "*.pyc" EXCLUDE)
install(FILES LICENSE DESTINATION share/${PROJECT_NAME})
include(test/mount.cmake)
if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    find_package(ament_cmake_pytest REQUIRED)
    find_package(launch_testing_ament_cmake REQUIRED)
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../../test/startup/startup_probe.cpp")
        add_executable(startup_probe ../../test/startup/startup_probe.cpp)
        target_link_libraries(startup_probe zlio_core)
    endif()
    include(test/interfaces.cmake)
    include(test/frontend.cmake)
    include(test/backend.cmake)
    include(test/bringup.cmake)
    get_property(package_tests DIRECTORY PROPERTY TESTS)
    set_property(TEST ${package_tests} APPEND PROPERTY ENVIRONMENT "PYTHONDONTWRITEBYTECODE=1")
endif()
ament_package()
