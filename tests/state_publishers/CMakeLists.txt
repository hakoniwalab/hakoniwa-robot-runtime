cmake_minimum_required(VERSION 3.21)
project(hakoniwa-robot-runtime-state-publishers-test LANGUAGES CXX)

set(RUNTIME_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../..")
set(HAKONIWA_MUJOCO_ROBOTS_ROOT "${RUNTIME_ROOT}/../hakoniwa-mujoco-robots"
    CACHE PATH "MuJoCo Robots source")
set(HAKONIWA_PDU_TYPES_DIR "${RUNTIME_ROOT}/../hakoniwa-pdu-registry/pdu/types"
    CACHE PATH "Generated PDU types")
set(MUJOCO_ROOT "" CACHE PATH "MuJoCo SDK root")
find_package(hakoniwa_pdu_endpoint CONFIG REQUIRED)
include("${RUNTIME_ROOT}/cmake/HakoniwaRobotRuntimeStatePublishers.cmake")

enable_testing()
add_compile_options(-Wall -Wextra)
foreach(variant IN ITEMS plain directive)
    set(definitions)
    if(variant STREQUAL "directive")
        set(definitions ${HAKO_RUNTIME_PLANT_DIRECTIVE_DEFINE}=1)
    endif()
    hakoniwa_robot_runtime_add_state_publishers(publishers-${variant}
        PDU_TYPES_DIR "${HAKONIWA_PDU_TYPES_DIR}" DEFINITIONS ${definitions})
    add_executable(test-${variant} test_state_publishers.cpp)
    target_link_libraries(test-${variant} PRIVATE publishers-${variant} nlohmann_json::nlohmann_json)
    target_compile_options(test-${variant} PRIVATE -UNDEBUG)
    add_test(NAME state-publishers-${variant} COMMAND test-${variant}
        "${CMAKE_CURRENT_SOURCE_DIR}/states.json" "${CMAKE_CURRENT_BINARY_DIR}/invalid-${variant}.json")
endforeach()

add_executable(test-udp test_udp.cpp)
target_include_directories(test-udp PRIVATE "${HAKONIWA_PDU_TYPES_DIR}")
target_link_libraries(test-udp PRIVATE publishers-plain hakoniwa_pdu_endpoint::hakoniwa_pdu_endpoint)
target_compile_options(test-udp PRIVATE -UNDEBUG)
add_test(NAME state-publishers-udp COMMAND test-udp "${CMAKE_CURRENT_SOURCE_DIR}")
set_tests_properties(state-publishers-udp PROPERTIES TIMEOUT 10)

find_package(Python3 QUIET COMPONENTS Interpreter)
if(Python3_Interpreter_FOUND)
    execute_process(COMMAND "${Python3_EXECUTABLE}" -c "import jsonschema"
        RESULT_VARIABLE has_schema ERROR_QUIET)
    if(has_schema EQUAL 0)
        add_test(NAME state-publishers-schema COMMAND "${Python3_EXECUTABLE}" -c
            "import json, jsonschema, sys; jsonschema.validate(json.load(open(sys.argv[1])), json.load(open(sys.argv[2])))"
            "${CMAKE_CURRENT_SOURCE_DIR}/states.json"
            "${RUNTIME_ROOT}/schemas/runtime/state-publishers.schema.json")
    endif()
endif()
