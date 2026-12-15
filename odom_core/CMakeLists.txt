cmake_minimum_required(VERSION 3.22)
project(odom_core VERSION 0.0.1 LANGUAGES CXX)

# Pure C++17 core: no ROS, no px4_msgs (ci/scripts/check_boundaries.py enforces it).
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(ODOM_SANITIZER "" CACHE STRING "Sanitizer build: '', tsan or asan-ubsan")
option(ODOM_LOCKSTEP "Build the deterministic single-thread runner" OFF)
option(ODOM_BUILD_TESTS "Build unit tests" ON)

# Rule 10: no exceptions, no RTTI, warnings are errors.
set(ODOM_CORE_FLAGS
  -fno-exceptions -fno-rtti
  -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Werror)

if(ODOM_SANITIZER STREQUAL "tsan")
  set(ODOM_SAN_FLAGS -fsanitize=thread -fno-omit-frame-pointer)
elseif(ODOM_SANITIZER STREQUAL "asan-ubsan")
  set(ODOM_SAN_FLAGS -fsanitize=address,undefined -fno-sanitize-recover=all
    -fno-omit-frame-pointer)
elseif(NOT ODOM_SANITIZER STREQUAL "")
  message(FATAL_ERROR "Unknown ODOM_SANITIZER '${ODOM_SANITIZER}'")
endif()
add_compile_options(${ODOM_SAN_FLAGS})
add_link_options(${ODOM_SAN_FLAGS})

find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(ODOM_GEN_INC "${CMAKE_CURRENT_BINARY_DIR}/generated/include")
set(ODOM_PARAMS_HDR "${ODOM_GEN_INC}/odom_core/types/params_generated.hpp")
add_custom_command(OUTPUT "${ODOM_PARAMS_HDR}"
  COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/../ci/scripts/gen_params.py"
    --input "${CMAKE_CURRENT_SOURCE_DIR}/../docs/icd/params_m15.yaml" --output "${ODOM_PARAMS_HDR}"
  DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/../docs/icd/params_m15.yaml"
    "${CMAKE_CURRENT_SOURCE_DIR}/../ci/scripts/gen_params.py")
add_library(odom_core src/build_info.cpp src/map/oct_vox_map.cpp src/log/mcap_writer.cpp
  src/log/flight_recorder.cpp src/log/log_dir_scan.cpp src/preprocess/body_filter.cpp
  "${ODOM_PARAMS_HDR}")
add_library(odom_core::odom_core ALIAS odom_core)
target_include_directories(odom_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<BUILD_INTERFACE:${ODOM_GEN_INC}>
  $<INSTALL_INTERFACE:include>)
target_compile_options(odom_core PRIVATE ${ODOM_CORE_FLAGS})
target_compile_definitions(odom_core PUBLIC
  ODOM_LOCKSTEP=$<BOOL:${ODOM_LOCKSTEP}>)

if(ODOM_BUILD_TESTS)
  enable_testing()
  find_package(GTest REQUIRED)
  add_executable(odom_core_tests test/test_build_info.cpp
    test/test_types_and_concurrency.cpp test/test_oct_vox_map.cpp test/test_mcap_writer.cpp
    test/test_flight_recorder.cpp test/test_flight_recorder_m16.cpp test/test_body_filter.cpp)
  # Tests may use exceptions (gtest); the library itself may not.
  target_compile_options(odom_core_tests PRIVATE -Wall -Wextra -Werror)
  target_link_libraries(odom_core_tests PRIVATE odom_core GTest::gtest_main)
  add_executable(odom_core_alloc_trap_tests test/test_alloc_trap.cpp)
  target_compile_options(odom_core_alloc_trap_tests PRIVATE -Wall -Wextra -Werror)
  target_link_libraries(odom_core_alloc_trap_tests PRIVATE odom_core GTest::gtest_main)
  include(GoogleTest)
  # Fault-injection binary: interposes readdir()/fsync(), so it stays apart from odom_core_tests.
  add_executable(odom_core_fault_tests test/test_flight_recorder_faults.cpp
    test/test_flight_recorder_lifecycle.cpp test/fr_fault_hooks.cpp)
  target_compile_options(odom_core_fault_tests PRIVATE -Wall -Wextra -Werror)
  target_link_libraries(odom_core_fault_tests PRIVATE odom_core GTest::gtest_main ${CMAKE_DL_LIBS})
  gtest_discover_tests(odom_core_tests)
  gtest_discover_tests(odom_core_fault_tests)
  gtest_discover_tests(odom_core_alloc_trap_tests)
endif()

install(TARGETS odom_core EXPORT odom_coreTargets ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(FILES "${ODOM_PARAMS_HDR}" DESTINATION include/odom_core/types)
