cmake_minimum_required(VERSION 3.20)
project(audio2_whisper_stt)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(CURL REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(audio2_stream REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
# whisper_cpp_vendor installs whisper.cpp with its CMake package configuration
find_package(whisper_cpp_vendor REQUIRED)
find_package(whisper REQUIRED)

# The engine, without its plugin export, so the tests can use it directly
add_library(${PROJECT_NAME}_engine STATIC
  src/ModelStore.cpp
  src/SpeechSegmenter.cpp
  src/WhisperSttEngine.cpp
)
set_target_properties(${PROJECT_NAME}_engine PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME}_engine PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(${PROJECT_NAME}_engine PUBLIC
  audio2_stream::stt_engine
  ament_index_cpp::ament_index_cpp
  rclcpp::rclcpp
  whisper
  PRIVATE
  CURL::libcurl
  OpenSSL::Crypto
)

# The engine plugin "whisper"
add_library(${PROJECT_NAME} SHARED src/plugin.cpp)
target_link_libraries(${PROJECT_NAME} PRIVATE ${PROJECT_NAME}_engine pluginlib::pluginlib)
pluginlib_export_plugin_description_file(audio2_stream plugins.xml)

install(TARGETS ${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  set(ament_cmake_cpplint_FOUND TRUE)
  # The code is formatted for the uncrustify of newer distros, as in audio2_stream
  if("$ENV{ROS_DISTRO}" STREQUAL "humble")
    set(ament_cmake_uncrustify_FOUND TRUE)
  endif()
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  # Speech segmentation, without models
  ament_add_gtest(test_speech_segmenter test/test_speech_segmenter.cpp)
  target_link_libraries(test_speech_segmenter ${PROJECT_NAME}_engine)

  # The list of models, finding them, and downloading them (from files, without the network)
  ament_add_gtest(test_model_store test/test_model_store.cpp)
  target_link_libraries(test_model_store ${PROJECT_NAME}_engine OpenSSL::Crypto)

  # Transcription of a recording with the models whisper_cpp_vendor installs
  ament_add_gtest(test_whisper_engine test/test_whisper_engine.cpp TIMEOUT 300)
  target_link_libraries(test_whisper_engine ${PROJECT_NAME}_engine)
  find_library(SNDFILE_LIBRARIES NAMES sndfile REQUIRED)
  target_link_libraries(test_whisper_engine ${SNDFILE_LIBRARIES})
endif()

ament_package()
