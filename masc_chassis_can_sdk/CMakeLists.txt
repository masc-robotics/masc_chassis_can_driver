cmake_minimum_required(VERSION 3.16)
project(masc_chassis_can_sdk VERSION 0.1.0 LANGUAGES CXX)

find_package(Threads REQUIRED)

set(MASC_CHASSIS_CAN_SDK_SOURCES
    src/chassis_protocol.cpp
    src/chassis_sdk.cpp
    src/unsupported_can_transport.cpp
)

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    list(APPEND MASC_CHASSIS_CAN_SDK_SOURCES src/socketcan_transport.cpp)
endif()

add_library(masc_chassis_can_sdk
    ${MASC_CHASSIS_CAN_SDK_SOURCES}
)

target_compile_features(masc_chassis_can_sdk PUBLIC cxx_std_17)

target_include_directories(masc_chassis_can_sdk
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
    target_compile_options(masc_chassis_can_sdk PRIVATE -Wall -Wextra -Wpedantic)
endif()

target_link_libraries(masc_chassis_can_sdk PUBLIC Threads::Threads)

option(MASC_CHASSIS_CAN_SDK_BUILD_TESTS "Build MASC chassis CAN SDK tests" ON)
option(MASC_CHASSIS_CAN_SDK_BUILD_EXAMPLES "Build MASC chassis CAN SDK examples" ON)

if(MASC_CHASSIS_CAN_SDK_BUILD_EXAMPLES)
    add_executable(masc_chassis_can_sdk_demo
        examples/chassis_can_sdk_demo.cpp
    )
    target_link_libraries(masc_chassis_can_sdk_demo PRIVATE masc_chassis_can_sdk)
endif()

if(MASC_CHASSIS_CAN_SDK_BUILD_TESTS)
    enable_testing()

    add_executable(masc_chassis_can_sdk_protocol_tests
        tests/protocol_tests.cpp
    )
    target_link_libraries(masc_chassis_can_sdk_protocol_tests PRIVATE masc_chassis_can_sdk)
    add_test(NAME masc_chassis_can_sdk_protocol_tests COMMAND masc_chassis_can_sdk_protocol_tests)

    add_executable(masc_chassis_can_sdk_runtime_tests
        tests/runtime_tests.cpp
    )
    target_link_libraries(masc_chassis_can_sdk_runtime_tests PRIVATE masc_chassis_can_sdk)
    add_test(NAME masc_chassis_can_sdk_runtime_tests COMMAND masc_chassis_can_sdk_runtime_tests)
endif()
