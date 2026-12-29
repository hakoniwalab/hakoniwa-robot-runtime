cmake_minimum_required(VERSION 3.21)
project(hakoniwa_robot_runtime LANGUAGES C CXX)

# Standalone, caller-driven Runtime. The existing asset consumers can continue
# to select source groups from HakoniwaRobotRuntimeSources.cmake.
include(GNUInstallDirs)
include(cmake/HakoniwaRobotRuntimeSources.cmake)

set(HAKONIWA_MUJOCO_ROBOTS_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../hakoniwa-mujoco-robots"
    CACHE PATH "MuJoCo Robots source")
set(HAKONIWA_SENSOR_ADAPTER_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../hakoniwa-sensor-adapter"
    CACHE PATH "Sensor Adapter source")
set(MUJOCO_ROOT "" CACHE PATH "MuJoCo SDK root (include/, lib/)")

find_package(Threads REQUIRED)
if(NOT TARGET mujoco::mujoco)
    if(NOT MUJOCO_ROOT)
        message(FATAL_ERROR "Set MUJOCO_ROOT to the MuJoCo SDK or provide mujoco::mujoco")
    endif()
    file(READ "${CMAKE_CURRENT_SOURCE_DIR}/MUJOCO_VERSION.txt" mujoco_version)
    string(STRIP "${mujoco_version}" mujoco_version)
    find_path(HAKO_RUNTIME_MUJOCO_INCLUDE_DIR mujoco/mujoco.h
        PATHS "${MUJOCO_ROOT}/include" REQUIRED NO_DEFAULT_PATH)
    find_library(HAKO_RUNTIME_MUJOCO_LIBRARY
        NAMES "mujoco.${mujoco_version}" "libmujoco.so.${mujoco_version}" mujoco
        PATHS "${MUJOCO_ROOT}/lib" REQUIRED NO_DEFAULT_PATH)
    add_library(hako_runtime_mujoco UNKNOWN IMPORTED)
    set_target_properties(hako_runtime_mujoco PROPERTIES
        IMPORTED_LOCATION "${HAKO_RUNTIME_MUJOCO_LIBRARY}"
        INTERFACE_INCLUDE_DIRECTORIES "${HAKO_RUNTIME_MUJOCO_INCLUDE_DIR}")
    add_library(mujoco::mujoco ALIAS hako_runtime_mujoco)
endif()

if(NOT TARGET nlohmann_json::nlohmann_json)
    set(json_include "${HAKONIWA_MUJOCO_ROBOTS_ROOT}/thirdparty/nolman/single_include")
    if(NOT EXISTS "${json_include}/nlohmann/json.hpp")
        message(FATAL_ERROR "MuJoCo Robots JSON submodule is missing: ${json_include}")
    endif()
    add_library(hako_runtime_json INTERFACE)
    target_include_directories(hako_runtime_json SYSTEM INTERFACE "${json_include}")
    add_library(nlohmann_json::nlohmann_json ALIAS hako_runtime_json)
endif()

set(catalog_path "${CMAKE_CURRENT_SOURCE_DIR}/catalog/sensor-implementations.json")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${catalog_path}")
file(READ "${catalog_path}" HAKO_RUNTIME_SENSOR_CATALOG_JSON)
configure_file(cmake/embedded_sensor_catalog.hpp.in
    "${CMAKE_CURRENT_BINARY_DIR}/generated/embedded_sensor_catalog.hpp" @ONLY)

add_library(hakoniwa_robot_runtime SHARED
    "${HAKONIWA_SENSOR_ADAPTER_ROOT}/src/reference/reference_implementation.cpp"
    ${HAKO_RUNTIME_EMBEDDED_SOURCES}
    ${HAKO_RUNTIME_ACTUATOR_LOOP_SOURCES}
    ${HAKO_RUNTIME_ACTUATOR_MANIFEST_SOURCES}
    ${HAKO_RUNTIME_MOBILE_BASE_MANIFEST_SOURCES}
    ${HAKO_RUNTIME_MUJOCO_PLANT_SOURCES}
    ${HAKO_RUNTIME_SENSOR_REGISTRY_SOURCES}
    ${HAKO_RUNTIME_SENSOR_MUJOCO_SOURCES}
    ${HAKO_RUNTIME_SENSOR_MANIFEST_SOURCES}
    "${HAKO_RUNTIME_SRC_DIR}/factory/manifest_factory_manifest.cpp")
add_library(hakoniwa::robot_runtime ALIAS hakoniwa_robot_runtime)
target_compile_features(hakoniwa_robot_runtime PRIVATE cxx_std_20)
target_compile_definitions(hakoniwa_robot_runtime PRIVATE
    HAKO_ROBOT_RUNTIME_EMBEDDED_EXPORTS
    ${HAKO_RUNTIME_MOBILE_BASE_DEFINE}=1
    ${HAKO_RUNTIME_SENSOR_DEFINE}=1
    HAKONIWA_ROBOT_RUNTIME_EMBEDDED_SENSOR_CATALOG=1
    HAKONIWA_ROBOT_RUNTIME_HEADLESS_SENSORS=1
    HAKO_MUJOCO_ROBOTS_ENABLE_RAY_CASTER)
target_include_directories(hakoniwa_robot_runtime
    PUBLIC
        $<BUILD_INTERFACE:${HAKO_RUNTIME_INCLUDE_DIR}>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    PRIVATE
        "${HAKO_RUNTIME_SRC_DIR}" "${HAKO_RUNTIME_THIRD_PARTY_INCLUDE_DIR}"
        "${CMAKE_CURRENT_BINARY_DIR}/generated"
        "${HAKONIWA_MUJOCO_ROBOTS_ROOT}/src"
        "${HAKONIWA_MUJOCO_ROBOTS_ROOT}/include"
        "${HAKONIWA_SENSOR_ADAPTER_ROOT}/include")
target_link_libraries(hakoniwa_robot_runtime PRIVATE
    mujoco::mujoco nlohmann_json::nlohmann_json Threads::Threads)
set_target_properties(hakoniwa_robot_runtime PROPERTIES
    EXPORT_NAME robot_runtime
    CXX_VISIBILITY_PRESET hidden
    VISIBILITY_INLINES_HIDDEN ON)
if(MUJOCO_ROOT)
    set_target_properties(hakoniwa_robot_runtime PROPERTIES
        BUILD_RPATH "${MUJOCO_ROOT}/lib"
        INSTALL_RPATH "${MUJOCO_ROOT}/lib")
endif()

install(TARGETS hakoniwa_robot_runtime EXPORT hakoniwa_robot_runtime_targets
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(FILES
    include/hakoniwa/robot_runtime/embedded/runtime.h
    include/hakoniwa/robot_runtime/embedded/types.h
    include/hakoniwa/robot_runtime/embedded/io_extension.h
    include/hakoniwa/robot_runtime/embedded/state.h
    include/hakoniwa/robot_runtime/embedded/sensor_implementation.hpp
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/hakoniwa/robot_runtime/embedded)
install(FILES include/hakoniwa/robot_runtime/runtime/state/stateful_part.hpp
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/hakoniwa/robot_runtime/runtime/state)
install(FILES include/hakoniwa/robot_runtime/runtime/sensor/sensor_state_io.hpp
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/hakoniwa/robot_runtime/runtime/sensor)
install(FILES include/hakoniwa/robot_runtime/adapters/physics/mujoco/mujoco_state.hpp
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/hakoniwa/robot_runtime/adapters/physics/mujoco)
install(EXPORT hakoniwa_robot_runtime_targets
    FILE hakoniwa_robot_runtime-config.cmake
    NAMESPACE hakoniwa::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/hakoniwa_robot_runtime)

if(PROJECT_IS_TOP_LEVEL)
    include(CTest)
    if(BUILD_TESTING)
        add_executable(hako-embedded-runtime-test tests/test_embedded_runtime.c)
        target_link_libraries(hako-embedded-runtime-test PRIVATE hakoniwa::robot_runtime)
        add_test(NAME embedded-runtime COMMAND hako-embedded-runtime-test
            "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/embedded/manifest.json")
        # The composition API is internal to the built library.
        get_target_property(embedded_sources hakoniwa_robot_runtime SOURCES)
        add_executable(hako-embedded-parts-test tests/test_embedded_parts.cpp ${embedded_sources})
        add_executable(hako-embedded-state-test tests/test_embedded_state.cpp
            ${embedded_sources} ${HAKO_RUNTIME_PLANT_DIRECTIVE_MANIFEST_SOURCES})
        add_executable(hako-embedded-mirror-test tests/test_embedded_mirror.cpp
            ${embedded_sources} ${HAKO_RUNTIME_PLANT_DIRECTIVE_MANIFEST_SOURCES})
        foreach(target hako-embedded-parts-test hako-embedded-mirror-test hako-embedded-state-test)
            target_compile_features(${target} PRIVATE cxx_std_20)
            foreach(property COMPILE_DEFINITIONS INCLUDE_DIRECTORIES LINK_LIBRARIES BUILD_RPATH)
                get_target_property(value hakoniwa_robot_runtime ${property})
                set_property(TARGET ${target} PROPERTY ${property} "${value}")
            endforeach()
        endforeach()
        set(embedded_fixture "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/embedded")
        add_test(NAME embedded-parts COMMAND hako-embedded-parts-test
            "${embedded_fixture}" "${CMAKE_CURRENT_BINARY_DIR}/parts-camera")
        target_compile_definitions(hako-embedded-state-test PRIVATE ${HAKO_RUNTIME_PLANT_DIRECTIVE_DEFINE}=1)
        add_test(NAME embedded-state COMMAND hako-embedded-state-test
            "${CMAKE_CURRENT_BINARY_DIR}/embedded-state")
        # The headers alone, as a program without the Runtime uses them, also in C++17.
        add_executable(hako-mujoco-state-test tests/test_mujoco_state.cpp)
        set_target_properties(hako-mujoco-state-test PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
        target_include_directories(hako-mujoco-state-test PRIVATE include)
        foreach(property LINK_LIBRARIES BUILD_RPATH)
            get_target_property(value hakoniwa_robot_runtime ${property})
            set_property(TARGET hako-mujoco-state-test PROPERTY ${property} "${value}")
        endforeach()
        add_test(NAME mujoco-state COMMAND hako-mujoco-state-test)
        find_package(Python3 COMPONENTS Interpreter REQUIRED)
        set(state_target hako-embedded-state-test)
        set(state_flags "${CMAKE_CXX_FLAGS} -std=c++20")
        foreach(config DEBUG RELEASE RELWITHDEBINFO MINSIZEREL)
            string(APPEND state_flags " $<$<CONFIG:${config}>:${CMAKE_CXX_FLAGS_${config}}>")
        endforeach()
        string(APPEND state_flags
            " -D$<JOIN:$<TARGET_PROPERTY:${state_target},COMPILE_DEFINITIONS>, -D>"
            " -I\"$<JOIN:$<TARGET_PROPERTY:${state_target},INCLUDE_DIRECTORIES>,\" -I\">\""
            " $<JOIN:$<TARGET_PROPERTY:${state_target},COMPILE_OPTIONS>, >")
        add_test(NAME state-fields COMMAND "${Python3_EXECUTABLE}"
            "${CMAKE_CURRENT_SOURCE_DIR}/tools/state_fields.py"
            "${CMAKE_CXX_COMPILER}" "--compiler-id=${CMAKE_CXX_COMPILER_ID}" "--flags=${state_flags}")
        set_tests_properties(state-fields PROPERTIES SKIP_RETURN_CODE 77)
        target_compile_definitions(hako-embedded-mirror-test PRIVATE ${HAKO_RUNTIME_PLANT_DIRECTIVE_DEFINE}=1)
        add_test(NAME embedded-mirror COMMAND hako-embedded-mirror-test
            "${embedded_fixture}" "${CMAKE_CURRENT_BINARY_DIR}/mirror")
        add_executable(hako-embedded-mirror-disabled-test tests/test_embedded_mirror.cpp)
        target_compile_features(hako-embedded-mirror-disabled-test PRIVATE cxx_std_20)
        target_link_libraries(hako-embedded-mirror-disabled-test PRIVATE
            hakoniwa::robot_runtime nlohmann_json::nlohmann_json)
        add_test(NAME embedded-mirror-disabled COMMAND hako-embedded-mirror-disabled-test
            "${embedded_fixture}" "${CMAKE_CURRENT_BINARY_DIR}/mirror-disabled")
        add_executable(hako-embedded-manifest-test
            tests/test_embedded_manifest.cpp src/factory/manifest_factory_manifest.cpp)
        target_compile_features(hako-embedded-manifest-test PRIVATE cxx_std_20)
        target_include_directories(hako-embedded-manifest-test PRIVATE "${HAKO_RUNTIME_SRC_DIR}")
        target_link_libraries(hako-embedded-manifest-test PRIVATE nlohmann_json::nlohmann_json)
        add_test(NAME embedded-manifest-mode COMMAND hako-embedded-manifest-test
            "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/embedded/manifest.json")
        add_executable(hako-embedded-io-types-test
            tests/test_embedded_io_types.cpp src/embedded/io.cpp src/embedded/type_registry.cpp)
        target_compile_features(hako-embedded-io-types-test PRIVATE cxx_std_20)
        target_compile_definitions(hako-embedded-io-types-test PRIVATE
            ${HAKO_RUNTIME_MOBILE_BASE_DEFINE}=1 ${HAKO_RUNTIME_SENSOR_DEFINE}=1)
        target_include_directories(hako-embedded-io-types-test PRIVATE
            "${HAKO_RUNTIME_INCLUDE_DIR}" "${HAKO_RUNTIME_SRC_DIR}")
        target_link_libraries(hako-embedded-io-types-test PRIVATE Threads::Threads)
        add_test(NAME embedded-io-types COMMAND hako-embedded-io-types-test)
        add_executable(hako-sensor-registry-test tests/test_sensor_registry.cpp
            src/runtime/sensor/sensor_registry.cpp)
        target_compile_features(hako-sensor-registry-test PRIVATE cxx_std_20)
        target_include_directories(hako-sensor-registry-test PRIVATE
            "${HAKO_RUNTIME_SRC_DIR}" "${HAKONIWA_SENSOR_ADAPTER_ROOT}/include")
        add_test(NAME sensor-registry COMMAND hako-sensor-registry-test)

        add_executable(hako-embedded-touch-range-test tests/test_embedded_touch_range.cpp
            "${HAKONIWA_SENSOR_ADAPTER_ROOT}/src/reference/reference_implementation.cpp")
        target_compile_features(hako-embedded-touch-range-test PRIVATE cxx_std_20)
        target_include_directories(hako-embedded-touch-range-test PRIVATE
            "${HAKONIWA_SENSOR_ADAPTER_ROOT}/include")
        target_link_libraries(hako-embedded-touch-range-test PRIVATE
            hakoniwa::robot_runtime nlohmann_json::nlohmann_json)
        set(touch_range_fixture "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/embedded/touch_range")
        add_test(NAME embedded-touch-range COMMAND hako-embedded-touch-range-test "${touch_range_fixture}")
        add_test(NAME embedded-touch-legacy COMMAND hako-embedded-touch-range-test "${touch_range_fixture}" legacy)
        add_subdirectory(tests/embedded_extension)
        add_test(NAME runtime-source-catalog COMMAND
            "${CMAKE_COMMAND}" -P "${CMAKE_CURRENT_SOURCE_DIR}/tests/check_runtime_sources.cmake")
    endif()
endif()
