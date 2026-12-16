ament_add_gtest(frontend_config_test test/frontend/unit/config_test.cpp)
target_compile_definitions(frontend_config_test PRIVATE
    ZLIO_TEST_CONFIG="${PROJECT_SOURCE_DIR}/test/frontend/lio-single.yaml")
ament_add_gtest(frontend_state_test test/frontend/unit/state_test.cpp)
ament_add_gtest(frontend_input_test test/frontend/unit/input_test.cpp)
ament_add_gtest(frontend_estimation_test test/frontend/integration/estimation_test.cpp)
ament_add_gtest(frontend_initialization_test test/frontend/integration/initialization_test.cpp)
target_compile_definitions(frontend_initialization_test PRIVATE
    ZLIO_TEST_CONFIG="${PROJECT_SOURCE_DIR}/test/frontend/lio-single.yaml")
ament_add_gtest(frontend_map_test test/frontend/integration/map_test.cpp)
target_include_directories(frontend_map_test PRIVATE src/frontend/src)
ament_add_gtest(frontend_adapter_test test/frontend/ros/adapter_test.cpp
    src/frontend/apps/input.cpp src/frontend/apps/ros.cpp)
foreach(target frontend_config_test frontend_state_test frontend_input_test frontend_estimation_test
               frontend_map_test frontend_initialization_test frontend_adapter_test)
    target_link_libraries(${target} zlio_core Threads::Threads)
    set_tests_properties(${target} PROPERTIES TIMEOUT 30 LABELS "unit")
endforeach()
target_include_directories(frontend_adapter_test PRIVATE src/frontend src/frontend/src)
ament_target_dependencies(frontend_adapter_test geometry_msgs sensor_msgs nav_msgs)
set_tests_properties(frontend_estimation_test frontend_map_test frontend_initialization_test
    PROPERTIES LABELS "integration")
# 七个完整初始化场景在无优化插桩构建中需要更长的求解时间。
set_tests_properties(frontend_initialization_test PROPERTIES TIMEOUT 180)
add_launch_test(test/frontend/ros/test_lifecycle.py TARGET frontend_lifecycle_test TIMEOUT 60
    ARGS "config:=${PROJECT_SOURCE_DIR}/test/frontend/lio-single.yaml"
    LABELS "ros")
# 两种点云格式的协调恢复与独立前端自动恢复分别执行完整初始化。
add_launch_test(test/frontend/ros/test_sensor_pipeline.py TARGET frontend_sensor_pipeline_test TIMEOUT 240
    ARGS "node:=$<TARGET_FILE:zlio_node>" "config:=${PROJECT_SOURCE_DIR}/test/frontend/lio-single.yaml"
    LABELS "ros;integration")
add_launch_test(test/frontend/ros/test_visualization.py TARGET frontend_visualization_test TIMEOUT 60
    ARGS "node:=$<TARGET_FILE:zlio_visualizer>" LABELS "ros")

set_tests_properties(frontend_lifecycle_test frontend_visualization_test
    frontend_sensor_pipeline_test PROPERTIES
    ENVIRONMENT "ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_logs")

ament_add_gtest(zlio_dual_test test/frontend/unit/profile_test.cpp test/frontend/unit/duet_test.cpp test/frontend/unit/fixed_lag_test.cpp)
target_link_libraries(zlio_dual_test zlio_core Threads::Threads)
set_tests_properties(zlio_dual_test PROPERTIES TIMEOUT 60 LABELS "unit;duet")
