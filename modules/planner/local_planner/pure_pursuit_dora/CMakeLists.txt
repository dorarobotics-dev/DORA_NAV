cmake_minimum_required(VERSION 3.10)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    project(pure_pursuit_dora LANGUAGES CXX)
    include(CTest)
endif()

find_package(nlohmann_json REQUIRED)
option(BUILD_PURE_PURSUIT_DORA_NODE "Build the native Dora Pure Pursuit node" ON)

if(BUILD_PURE_PURSUIT_DORA_NODE)
    if(NOT EXISTS "${DORA_INCLUDE_DIR}/node_api.h" OR NOT EXISTS "${DORA_NODE_API_LIB}")
        message(FATAL_ERROR "Set DORA_INCLUDE_DIR and DORA_NODE_API_LIB, or BUILD_PURE_PURSUIT_DORA_NODE=OFF for core tests.")
    endif()
    find_package(Threads REQUIRED)
    find_package(OpenSSL REQUIRED)
    add_executable(pure_pursuit_dora_node
        src/pure_pursuit_dora_node.cpp src/pure_pursuit_component.cpp)
    target_compile_features(pure_pursuit_dora_node PRIVATE cxx_std_17)
    target_include_directories(pure_pursuit_dora_node PRIVATE include ${DORA_INCLUDE_DIR})
    target_link_libraries(pure_pursuit_dora_node PRIVATE nlohmann_json::nlohmann_json
        ${DORA_NODE_API_LIB} OpenSSL::Crypto Threads::Threads ${CMAKE_DL_LIBS})
endif()

if(BUILD_TESTING)
    add_executable(pure_pursuit_odometry_guard_test tests/odometry_guard_test.cpp)
    target_compile_features(pure_pursuit_odometry_guard_test PRIVATE cxx_std_17)
    target_include_directories(pure_pursuit_odometry_guard_test PRIVATE include)
    target_link_libraries(pure_pursuit_odometry_guard_test PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME pure_pursuit_odometry_guard_test COMMAND pure_pursuit_odometry_guard_test)
    if(BUILD_PURE_PURSUIT_DORA_NODE)
        add_test(NAME pure_pursuit_help COMMAND pure_pursuit_dora_node --help)
        # Exercise the production main with a failed status port, without SDK or libDora.
        add_executable(pure_pursuit_output_failure_fixture
            src/pure_pursuit_dora_node.cpp src/pure_pursuit_component.cpp
            ${CMAKE_CURRENT_SOURCE_DIR}/../../../../tests/g1_odometry/fixtures/consumer_output_failure_stub.cpp)
        target_compile_features(pure_pursuit_output_failure_fixture PRIVATE cxx_std_17)
        target_include_directories(pure_pursuit_output_failure_fixture PRIVATE include ${DORA_INCLUDE_DIR})
        target_link_libraries(pure_pursuit_output_failure_fixture PRIVATE nlohmann_json::nlohmann_json)
        find_program(PURE_PURSUIT_TEST_PYTHON NAMES python3)
        if(PURE_PURSUIT_TEST_PYTHON)
            add_test(NAME pure_pursuit_output_failure_check
                COMMAND ${PURE_PURSUIT_TEST_PYTHON}
                    ${CMAKE_CURRENT_SOURCE_DIR}/../../../../tests/g1_odometry/check_output_failure.py
                    --node $<TARGET_FILE:pure_pursuit_output_failure_fixture>
                    --config ${CMAKE_CURRENT_SOURCE_DIR}/config/odometry_guard.json)
        endif()
    endif()
endif()
