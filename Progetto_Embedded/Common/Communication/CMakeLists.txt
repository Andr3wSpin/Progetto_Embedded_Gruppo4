cmake_minimum_required(VERSION 3.16)
project(RoverHeartbeatCodec LANGUAGES C)

set(ROVER_GENERATED_INCLUDE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../Generated"
    CACHE PATH "Directory with the canonical RoverCommon generated headers")
if(NOT EXISTS "${ROVER_GENERATED_INCLUDE_DIR}/HeartbeatPayload.h")
    message(FATAL_ERROR "Set ROVER_GENERATED_INCLUDE_DIR to the canonical generated headers")
endif()

add_library(rover_heartbeat_codec STATIC
    src/RoverHeartbeatCodec.c
    src/RoverSequenceRx.c
    src/RoverLamport.c)
target_compile_features(rover_heartbeat_codec PUBLIC c_std_11)
target_include_directories(rover_heartbeat_codec PUBLIC include "${ROVER_GENERATED_INCLUDE_DIR}")
add_executable(test_heartbeat_codec tests/test_heartbeat_codec.c)
target_link_libraries(test_heartbeat_codec PRIVATE rover_heartbeat_codec)
add_executable(test_sequence_rx tests/test_sequence_rx.c)
target_link_libraries(test_sequence_rx PRIVATE rover_heartbeat_codec)
add_executable(test_lamport tests/test_lamport.c)
target_link_libraries(test_lamport PRIVATE rover_heartbeat_codec)
foreach(t rover_heartbeat_codec test_heartbeat_codec test_sequence_rx test_lamport)
    set_target_properties(${t} PROPERTIES C_EXTENSIONS OFF)
    if(MSVC)
        target_compile_options(${t} PRIVATE /W4 /WX /UPORTABLE_WORDSIZES)
    elseif(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${t} PRIVATE -Wall -Wextra -Werror -pedantic
            -Wconversion -Wsign-conversion -UPORTABLE_WORDSIZES)
    endif()
endforeach()

enable_testing()
add_test(NAME heartbeat_codec COMMAND test_heartbeat_codec)
add_test(NAME sequence_rx COMMAND test_sequence_rx)
add_test(NAME lamport COMMAND test_lamport)
