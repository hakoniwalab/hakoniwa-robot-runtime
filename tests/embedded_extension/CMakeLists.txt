cmake_minimum_required(VERSION 3.21)

# This directory can also be configured as a separate consumer of the
# installed Runtime. The provider only sees the public C headers.
if(CMAKE_CURRENT_SOURCE_DIR STREQUAL CMAKE_SOURCE_DIR)
    project(hako_embedded_external_io LANGUAGES C)
    find_package(hakoniwa_robot_runtime CONFIG REQUIRED)
    enable_testing()
endif()

add_library(hako_embedded_test_provider SHARED provider.c)
target_compile_features(hako_embedded_test_provider PRIVATE c_std_11)
target_link_libraries(hako_embedded_test_provider PRIVATE hakoniwa::robot_runtime)
set_target_properties(hako_embedded_test_provider PROPERTIES WINDOWS_EXPORT_ALL_SYMBOLS ON)

add_executable(hako-embedded-extension-test test_extension.c)
target_compile_features(hako-embedded-extension-test PRIVATE c_std_11)
target_link_libraries(hako-embedded-extension-test PRIVATE
    hako_embedded_test_provider hakoniwa::robot_runtime)
if(NOT WIN32)
    target_link_libraries(hako_embedded_test_provider PRIVATE m)
    target_link_libraries(hako-embedded-extension-test PRIVATE m)
endif()
if(UNIX)
    # Opt-in measurement, with no platform-dependent timing threshold in CTest.
    add_executable(hako-embedded-io-benchmark EXCLUDE_FROM_ALL benchmark.c)
    target_compile_features(hako-embedded-io-benchmark PRIVATE c_std_11)
    target_link_libraries(hako-embedded-io-benchmark PRIVATE hakoniwa::robot_runtime)
endif()
add_test(NAME embedded-external-io COMMAND hako-embedded-extension-test
    "${CMAKE_CURRENT_SOURCE_DIR}/../fixtures/embedded/manifest.json"
    "${CMAKE_CURRENT_SOURCE_DIR}/../fixtures/embedded/manifest-passive.json")
