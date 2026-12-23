cmake_minimum_required(VERSION 3.20)
project(audio2_websocket)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(APPLE)
  # As in audio2_stream: keep ld64 from linking the message packages' Python bindings
  add_link_options(-Wl,-dead_strip_dylibs)
endif()

find_package(ament_cmake REQUIRED)
find_package(audio2_stream REQUIRED)
find_package(audio2_stream_msgs REQUIRED)
find_package(ixwebsocket_vendor REQUIRED)
find_package(ixwebsocket REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)

# The wire format and endpoints, shared by the plugin and the tests
add_library(${PROJECT_NAME}_core STATIC src/wire_format.cpp src/endpoint.cpp)
set_target_properties(${PROJECT_NAME}_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME}_core PUBLIC src)
target_link_libraries(${PROJECT_NAME}_core PUBLIC
  audio2_stream::audio2_stream rclcpp::rclcpp ${audio2_stream_msgs_TARGETS})

# The audio transport plugin "websocket"
add_library(${PROJECT_NAME}_transport SHARED src/WebSocketTransport.cpp)
target_link_libraries(${PROJECT_NAME}_transport PRIVATE
  ${PROJECT_NAME}_core ixwebsocket::ixwebsocket pluginlib::pluginlib)
if(NOT APPLE AND NOT WIN32)
  # Keep IXWebSocket, a static library, inside the plugin: otherwise the static objects of a
  # program that has its own copy (such as the tests) take the place of the plugin's, and are
  # constructed and destroyed twice
  target_link_options(${PROJECT_NAME}_transport PRIVATE "LINKER:--exclude-libs,ALL")
endif()
pluginlib_export_plugin_description_file(audio2_stream plugins.xml)

install(TARGETS ${PROJECT_NAME}_transport
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # The code is formatted for the uncrustify of newer distros, as in audio2_stream
  if("$ENV{ROS_DISTRO}" STREQUAL "humble")
    set(ament_cmake_uncrustify_FOUND TRUE)
  endif()
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  # The wire format and endpoints
  ament_add_gtest(test_wire_format test/test_wire_format.cpp TIMEOUT 30)
  target_link_libraries(test_wire_format ${PROJECT_NAME}_core)
  # The transport, through pluginlib, between its servers and connections
  ament_add_gtest(test_websocket_transport test/test_websocket_transport.cpp TIMEOUT 60)
  target_link_libraries(test_websocket_transport
    ${PROJECT_NAME}_core ixwebsocket::ixwebsocket rclcpp::rclcpp)

  find_package(launch_testing_ament_cmake REQUIRED)
  set(LAUNCH_TEST_LIBRARY_DIRS)
  if(APPLE)
    # rclpy loads the message packages' type support libraries by name, through
    # DYLD_LIBRARY_PATH, which macOS removes when colcon runs the setup scripts through /bin/sh.
    # Have the test runner set it instead, as in audio2_stream.
    get_filename_component(AUDIO2_STREAM_MSGS_LIB_DIR
      "${audio2_stream_msgs_DIR}/../../../lib" ABSOLUTE)
    set(LAUNCH_TEST_LIBRARY_DIRS APPEND_LIBRARY_DIRS ${AUDIO2_STREAM_MSGS_LIB_DIR})
  endif()
  # A play-remote node streams a file over a WebSocket to a record node
  add_launch_test(test/test_websocket_nodes.launch.py TARGET test_websocket_nodes TIMEOUT 60
    ${LAUNCH_TEST_LIBRARY_DIRS})
endif()

ament_package()
