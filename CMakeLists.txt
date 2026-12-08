cmake_minimum_required(VERSION 3.16)
project(motor_stream VERSION 1.0.0 LANGUAGES CXX)

include(CTest)
option(MOTOR_STREAM_SANITIZERS "Enable ASan and UBSan where available" OFF)
function(configure_target target standard)
  set_target_properties(${target} PROPERTIES CXX_STANDARD ${standard}
    CXX_STANDARD_REQUIRED YES CXX_EXTENSIONS NO)
  if(MSVC)
    target_compile_options(${target} PRIVATE /W4 /utf-8)
  else()
    target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
  endif()
  if(MOTOR_STREAM_SANITIZERS)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang" AND NOT MSVC)
      target_compile_options(${target} PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
      target_link_options(${target} PUBLIC -fsanitize=address,undefined)
    else()
      message(FATAL_ERROR "Combined ASan/UBSan requires a GNU-style GCC or Clang toolchain")
    endif()
  endif()
endfunction()

add_library(motor_stream_core src/core/protocol.cpp src/core/receiver.cpp)
target_include_directories(motor_stream_core PUBLIC include)
configure_target(motor_stream_core 11)
add_library(motor_stream_host src/host/csv.cpp src/host/sender.cpp
  src/transport/serial.cpp src/sim/simulation.cpp)
target_link_libraries(motor_stream_host PUBLIC motor_stream_core)
target_include_directories(motor_stream_host PUBLIC src)
configure_target(motor_stream_host 17)
add_executable(motor-stream src/host/main.cpp)
target_link_libraries(motor-stream PRIVATE motor_stream_host)
target_compile_definitions(motor-stream PRIVATE
  MS_BUILD_OS="${CMAKE_SYSTEM_NAME}" MS_COMPILER="${CMAKE_CXX_COMPILER_ID}-${CMAKE_CXX_COMPILER_VERSION}"
  MS_BUILD_CONFIG="$<CONFIG>")
configure_target(motor-stream 17)

if(BUILD_TESTING)
  add_executable(motor-stream-tests tests/tests.cpp)
  target_link_libraries(motor-stream-tests PRIVATE motor_stream_host)
  configure_target(motor-stream-tests 17)
  add_test(NAME protocol-and-csv COMMAND motor-stream-tests codec)
  add_test(NAME receiver-and-session COMMAND motor-stream-tests receiver)
  add_test(NAME simulated-stream COMMAND motor-stream-tests simulation)
  add_test(NAME million-commands COMMAND motor-stream-tests million)
  set_tests_properties(million-commands PROPERTIES TIMEOUT 180 LABELS long)
endif()

set(arduino_lib "${CMAKE_CURRENT_BINARY_DIR}/arduino/MotorStream")
add_custom_target(arduino_library
  COMMAND ${CMAKE_COMMAND} -E make_directory "${arduino_lib}/src"
  COMMAND ${CMAKE_COMMAND} -E copy_directory "${CMAKE_CURRENT_SOURCE_DIR}/include/motor_stream"
    "${arduino_lib}/src/motor_stream"
  COMMAND ${CMAKE_COMMAND} -E copy "${CMAKE_CURRENT_SOURCE_DIR}/src/core/protocol.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/core/receiver.cpp" "${arduino_lib}/src"
  COMMAND ${CMAKE_COMMAND} -E copy "${CMAKE_CURRENT_SOURCE_DIR}/firmware/arduino/MotorStream.h"
    "${arduino_lib}/src"
  COMMAND ${CMAKE_COMMAND} -E copy "${CMAKE_CURRENT_SOURCE_DIR}/firmware/arduino/library.properties"
    "${arduino_lib}"
  VERBATIM)
