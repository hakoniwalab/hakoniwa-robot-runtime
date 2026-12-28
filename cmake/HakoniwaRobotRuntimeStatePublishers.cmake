include("${CMAKE_CURRENT_LIST_DIR}/HakoniwaRobotRuntimeSources.cmake")

function(hakoniwa_robot_runtime_add_state_publishers target)
    cmake_parse_arguments(PARSE_ARGV 1 ARG "" "PDU_TYPES_DIR" "DEFINITIONS")
    if(NOT TARGET hakoniwa_pdu_endpoint::hakoniwa_pdu_endpoint)
        message(FATAL_ERROR "State publishers require find_package(hakoniwa_pdu_endpoint CONFIG REQUIRED)")
    endif()
    if(NOT ARG_PDU_TYPES_DIR)
        message(FATAL_ERROR "State publishers require PDU_TYPES_DIR")
    endif()
    if(NOT HAKONIWA_MUJOCO_ROBOTS_ROOT)
        message(FATAL_ERROR "Set HAKONIWA_MUJOCO_ROBOTS_ROOT for the state PDU adapters")
    endif()
    if(NOT TARGET mujoco::mujoco AND NOT MUJOCO_ROOT)
        message(FATAL_ERROR "Set MUJOCO_ROOT or provide mujoco::mujoco for the SDK headers")
    endif()

    add_library(${target} STATIC
        ${HAKO_RUNTIME_STATE_PUBLISHERS_SOURCES}
        "${HAKO_RUNTIME_SRC_DIR}/runtime/publisher/joint_state_publisher.cpp"
        ${HAKO_RUNTIME_MOBILE_BASE_STATE_SOURCES}
        "${HAKO_RUNTIME_SRC_DIR}/adapters/endpoint/joint_state_pdu_writer.cpp"
        "${HAKO_RUNTIME_SRC_DIR}/adapters/endpoint/multi_dof_joint_state_pdu_writer.cpp")
    set_target_properties(${target} PROPERTIES
        POSITION_INDEPENDENT_CODE ON
        CXX_VISIBILITY_PRESET hidden
        VISIBILITY_INLINES_HIDDEN ON)
    target_compile_features(${target} PUBLIC cxx_std_20)
    target_compile_definitions(${target} PUBLIC ${ARG_DEFINITIONS})
    target_include_directories(${target} PUBLIC "${HAKO_RUNTIME_INCLUDE_DIR}"
        PRIVATE "${HAKO_RUNTIME_SRC_DIR}" "${ARG_PDU_TYPES_DIR}")
    # The writers use the MuJoCo Robots PDU adapters and their SDK headers.
    target_include_directories(${target} SYSTEM PRIVATE "${HAKONIWA_MUJOCO_ROBOTS_ROOT}/include")
    if(TARGET mujoco::mujoco)
        target_include_directories(${target} SYSTEM PRIVATE
            "$<TARGET_PROPERTY:mujoco::mujoco,INTERFACE_INCLUDE_DIRECTORIES>")
    else()
        target_include_directories(${target} SYSTEM PRIVATE "${MUJOCO_ROOT}/include")
    endif()
    # A system JSON package may also expose an older Endpoint.
    get_target_property(endpoint_headers hakoniwa_pdu_endpoint::hakoniwa_pdu_endpoint
        INTERFACE_INCLUDE_DIRECTORIES)
    target_include_directories(${target} SYSTEM BEFORE PRIVATE ${endpoint_headers})
    target_link_libraries(${target} PRIVATE
        hakoniwa_pdu_endpoint::hakoniwa_pdu_endpoint nlohmann_json::nlohmann_json)
endfunction()
