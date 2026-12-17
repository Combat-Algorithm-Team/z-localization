ament_add_pytest_test(bringup_composition_test test/bringup/test_composition.py TIMEOUT 30)
set_tests_properties(bringup_composition_test PROPERTIES LABELS "integration")

# 停车、运动和自动故障恢复分别启动真实前后端，为多次插桩初始化保留执行预算。
add_launch_test(test/bringup/test_reset_protocol.py TARGET bringup_reset_protocol_test TIMEOUT 240
    ARGS "config:=${PROJECT_SOURCE_DIR}/test/frontend/lio-single.yaml" LABELS "ros;integration")
set_tests_properties(bringup_reset_protocol_test PROPERTIES
    ENVIRONMENT "ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_logs")

add_launch_test(test/bringup/test_dual_pipeline.py TARGET bringup_dual_pipeline_test TIMEOUT 150
    LABELS "ros;integration;dual")
set_tests_properties(bringup_dual_pipeline_test PROPERTIES
    ENVIRONMENT "ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_logs")

add_launch_test(test/bringup/test_dual_pipeline.py TARGET bringup_dual_livox_test TIMEOUT 150
    LABELS "ros;integration;dual")
set_tests_properties(bringup_dual_livox_test PROPERTIES
    ENVIRONMENT "ZLIO_TEST_CUSTOM=1;ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_logs")

add_launch_test(test/bringup/test_dual_pipeline.py TARGET bringup_adaptive_base_test TIMEOUT 150
    LABELS "ros;integration;dual")
set_tests_properties(bringup_adaptive_base_test PROPERTIES
    ENVIRONMENT "ZLIO_TEST_ADAPTIVE=1;ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_logs")

add_launch_test(test/bringup/test_dual_pipeline.py TARGET bringup_adaptive_livox_test TIMEOUT 150
    LABELS "ros;integration;dual")
set_tests_properties(bringup_adaptive_livox_test PROPERTIES
    ENVIRONMENT "ZLIO_TEST_CUSTOM=1;ZLIO_TEST_ADAPTIVE=1;ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_logs")

add_launch_test(test/bringup/test_dual_pipeline.py TARGET bringup_navigation_output_test TIMEOUT 150
    LABELS "ros;integration;dual")
set_tests_properties(bringup_navigation_output_test PROPERTIES
    ENVIRONMENT "ZLIO_TEST_NAVIGATION=1;ZLIO_TEST_ADAPTIVE=1;ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_logs")
