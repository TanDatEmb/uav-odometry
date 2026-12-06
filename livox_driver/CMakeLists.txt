cmake_minimum_required(VERSION 3.22)
project(livox_driver VERSION 0.0.1 LANGUAGES CXX)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
foreach(p IN ITEMS ament_cmake diagnostic_msgs rclcpp rclcpp_components sensor_msgs Threads)
  find_package(${p} REQUIRED)
endforeach()
find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(LIVOX_GEN_INC "${CMAKE_CURRENT_BINARY_DIR}/generated/include")
set(LIVOX_PARAMS_HDR "${LIVOX_GEN_INC}/livox_driver/params_generated.hpp")
add_custom_command(OUTPUT "${LIVOX_PARAMS_HDR}"
  COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/../ci/scripts/gen_params.py"
    --input "${CMAKE_CURRENT_SOURCE_DIR}/../docs/icd/params_m15.yaml"
    --output "${LIVOX_PARAMS_HDR}" --namespace "livox_driver::params"
  DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/../docs/icd/params_m15.yaml"
    "${CMAKE_CURRENT_SOURCE_DIR}/../ci/scripts/gen_params.py")
add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/third_party/livox_sdk2/sdk_core" "${CMAKE_CURRENT_BINARY_DIR}/livox_sdk2" EXCLUDE_FROM_ALL)
add_library(livox_driver_core STATIC src/packet_decoder.cpp "${LIVOX_PARAMS_HDR}")
target_compile_features(livox_driver_core PUBLIC cxx_std_17)
target_include_directories(livox_driver_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${LIVOX_GEN_INC}> $<INSTALL_INTERFACE:include>)
target_compile_options(livox_driver_core PRIVATE -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Werror)
add_library(livox_driver_component SHARED src/livox_driver_node.cpp)
target_compile_options(livox_driver_component PRIVATE -Wall -Wextra -Wpedantic -Wshadow -Werror)
target_link_libraries(livox_driver_component PUBLIC livox_driver_core PRIVATE livox_lidar_sdk_static Threads::Threads)
# Hide SDK2 spdlog 1.3.1 so ROS 2 Jazzy spdlog 1.12 never collides at rclcpp::init.
target_link_options(livox_driver_component PRIVATE -Wl,--exclude-libs,liblivox_lidar_sdk_static.a)
ament_target_dependencies(livox_driver_component PUBLIC diagnostic_msgs rclcpp rclcpp_components sensor_msgs)
rclcpp_components_register_node(livox_driver_component PLUGIN "livox_driver::LivoxDriverNode" EXECUTABLE livox_driver_node)
install(TARGETS livox_driver_core livox_driver_component EXPORT export_${PROJECT_NAME} ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(FILES "${LIVOX_PARAMS_HDR}" DESTINATION include/livox_driver)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_packet_decoder test/test_packet_decoder.cpp)
  target_link_libraries(test_packet_decoder livox_driver_core)
  ament_add_gtest(test_livox_driver_node test/test_livox_driver_node.cpp)
  target_link_libraries(test_livox_driver_node livox_driver_component)
endif()
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(diagnostic_msgs rclcpp rclcpp_components sensor_msgs)
ament_package()
