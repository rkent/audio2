cmake_minimum_required(VERSION 3.20)
project(audio2_audio_common)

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
find_package(audio_common_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(unique_identifier_msgs REQUIRED)

set(BRIDGE_LIBRARIES
  audio2_stream::audio2_stream
  rclcpp::rclcpp
  ${audio2_stream_msgs_TARGETS}
  ${audio_common_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${unique_identifier_msgs_TARGETS}
)

# The bridges as composable components: audio2_audio_common::AudioCommonToAudio2 and
# audio2_audio_common::Audio2ToAudioCommon
add_library(${PROJECT_NAME}_components SHARED src/components.cpp)
target_link_libraries(${PROJECT_NAME}_components PRIVATE
  ${BRIDGE_LIBRARIES} rclcpp_components::component)
rclcpp_components_register_nodes(${PROJECT_NAME}_components
  "audio2_audio_common::AudioCommonToAudio2"
  "audio2_audio_common::Audio2ToAudioCommon")

add_executable(audio_common_to_audio2 src/audio_common_to_audio2_node.cpp)
add_executable(audio2_to_audio_common src/audio2_to_audio_common_node.cpp)
foreach(node audio_common_to_audio2 audio2_to_audio_common)
  target_link_libraries(${node} PRIVATE ${BRIDGE_LIBRARIES})
endforeach()

# The audio transport plugin "audio_common", by which audio2 nodes receive audio_common audio
add_library(${PROJECT_NAME}_transport SHARED src/AudioCommonTransport.cpp)
target_link_libraries(${PROJECT_NAME}_transport PRIVATE
  ${BRIDGE_LIBRARIES} pluginlib::pluginlib)
pluginlib_export_plugin_description_file(audio2_stream plugins.xml)

install(TARGETS ${PROJECT_NAME}_components ${PROJECT_NAME}_transport
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS audio_common_to_audio2 audio2_to_audio_common
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # The code is formatted for the uncrustify of newer distros, as in audio2_stream
  if("$ENV{ROS_DISTRO}" STREQUAL "humble")
    set(ament_cmake_uncrustify_FOUND TRUE)
  endif()
  ament_lint_auto_find_test_dependencies()

  find_package(launch_testing_ament_cmake REQUIRED)
  # Both bridges, between the two kinds of message
  add_launch_test(test/test_bridges.launch.py TARGET test_bridges TIMEOUT 60)
endif()

ament_package()
