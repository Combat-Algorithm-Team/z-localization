ament_add_gtest(backend_continuous_test test/backend/unit/reference_index_test.cpp
    test/backend/unit/shadow_matcher_test.cpp)
target_link_libraries(backend_continuous_test backend_core)
target_include_directories(backend_continuous_test PRIVATE test/backend/support)
set_tests_properties(backend_continuous_test PROPERTIES TIMEOUT 90 LABELS "unit")
ament_add_gtest(backend_fusion_test test/backend/unit/startup_alignment_test.cpp test/backend/unit/fusion_test.cpp)
ament_add_gtest(backend_measurement_test test/backend/unit/measurement_test.cpp)
ament_add_gtest(backend_lifecycle_test test/backend/unit/lifecycle_test.cpp test/backend/unit/frontend_session_test.cpp
    src/backend/apps/frontend_session.cpp)
ament_add_gtest(backend_graph_test test/backend/integration/graph_test.cpp)
ament_add_gtest(backend_innovation_test test/backend/integration/innovation_test.cpp)
ament_add_gtest(backend_uwb_factor_test test/backend/integration/uwb_factor_test.cpp)
ament_add_gtest(backend_relocalization_test test/backend/integration/relocalization_test.cpp)
ament_add_gtest(backend_localization_test
    test/backend/integration/localization_test.cpp
    test/backend/integration/localization_reset_test.cpp
    test/backend/integration/localization_discontinuity_test.cpp
    test/backend/integration/localization_continuity_test.cpp
    test/backend/integration/pose_output_test.cpp)
ament_add_gtest(backend_descriptor_test test/backend/integration/descriptor_test.cpp)
ament_add_gtest(backend_calibration_test test/backend/tools/body_calibration_test.cpp
    src/backend/tools/body_calibration.cpp)
ament_add_gtest(backend_storage_test test/backend/integration/storage_test.cpp)
target_link_options(backend_storage_test PRIVATE "LINKER:--wrap=fsync")
ament_add_gtest(backend_cleanup_test test/backend/tools/cleanup_test.cpp)
foreach(target backend_fusion_test backend_measurement_test backend_lifecycle_test backend_graph_test
               backend_storage_test backend_cleanup_test backend_innovation_test backend_uwb_factor_test
               backend_relocalization_test backend_localization_test backend_descriptor_test
               backend_calibration_test)
    target_link_libraries(${target} backend_core)
    target_include_directories(${target} PRIVATE test/backend/support)
    set_tests_properties(${target} PROPERTIES TIMEOUT 30 LABELS "unit")
endforeach()
set_tests_properties(backend_localization_test backend_relocalization_test PROPERTIES TIMEOUT 120)
target_include_directories(backend_lifecycle_test PRIVATE src/backend src/backend/src)
target_link_libraries(backend_cleanup_test backend_map_cleanup)
target_include_directories(backend_calibration_test PRIVATE src/backend/tools)
set_tests_properties(backend_calibration_test PROPERTIES LABELS "tools;integration")
set_tests_properties(backend_graph_test backend_storage_test backend_innovation_test
    backend_uwb_factor_test backend_relocalization_test backend_localization_test
    backend_descriptor_test PROPERTIES LABELS "integration")
set_tests_properties(backend_cleanup_test PROPERTIES LABELS "geometry;tools")
ament_add_pytest_test(backend_tools_test test/backend/tools/test_map_tools.py TIMEOUT 90
    ENV "BACKEND_BINARY_DIR=$<TARGET_FILE_DIR:clean_map_bundle>")
ament_add_pytest_test(backend_launch_config_test test/backend/ros/test_launch_config.py TIMEOUT 30)
set_tests_properties(backend_tools_test PROPERTIES LABELS "tools;integration")
set_tests_properties(backend_launch_config_test PROPERTIES LABELS "unit")
add_launch_test(test/backend/ros/test_calibration_launch.py TARGET backend_calibration_launch_test
    TIMEOUT 60 LABELS "ros")
add_launch_test(test/backend/ros/test_map_service.py TARGET backend_map_service_test TIMEOUT 90
    ARGS "node:=$<TARGET_FILE:backend_node>" LABELS "ros")

# 大数据验收需显式启用，指定数据文件缺失时配置失败。
ament_add_pytest_test(backend_evaluation_metrics_test test/backend/evaluation/test_metrics.py TIMEOUT 30)
set_tests_properties(backend_evaluation_metrics_test PROPERTIES LABELS "unit")
set(LOCALIZATION_TEST_DATA_DIR "" CACHE PATH "公开 stairs-native 标签快照目录")
if(LOCALIZATION_TEST_DATA_DIR)
    foreach(file geometry.bin labels.bin manifest.json)
        if(NOT EXISTS "${LOCALIZATION_TEST_DATA_DIR}/${file}")
            message(FATAL_ERROR "Missing evaluation input: ${LOCALIZATION_TEST_DATA_DIR}/${file}")
        endif()
    endforeach()
    add_executable(cleanup_dataset_driver test/backend/evaluation/cleanup_dataset.cpp)
    target_link_libraries(cleanup_dataset_driver backend_map_cleanup)
    ament_add_pytest_test(backend_labeled_cleanup_test test/backend/evaluation/test_labeled_cleanup.py
        TIMEOUT 180 ENV "LOCALIZATION_TEST_DATA_DIR=${LOCALIZATION_TEST_DATA_DIR}"
        "CLEANUP_DATASET_DRIVER=$<TARGET_FILE:cleanup_dataset_driver>")
    set_tests_properties(backend_labeled_cleanup_test PROPERTIES LABELS "evaluation" RUN_SERIAL TRUE)
endif()


set_tests_properties(backend_map_service_test backend_calibration_launch_test PROPERTIES
    ENVIRONMENT "ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_logs")

foreach(enabled true false)
    add_launch_test(test/backend/ros/test_startup_uwb.py TARGET backend_startup_uwb_${enabled} TIMEOUT 75
        ARGS "enabled:=${enabled}" LABELS "ros;integration")
endforeach()
