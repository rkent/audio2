cmake_minimum_required(VERSION 3.20)
project(audio2_sherpa_stt)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(WIN32)
  # Keep windows.h (pulled in by curl) from defining min/max macros
  add_compile_definitions(NOMINMAX)
elseif(APPLE)
  # Linking a message package's targets also links its Python bindings, which need symbols
  # from a Python interpreter. GNU ld drops unused libraries (--as-needed); ld64 keeps them
  # unless told to, and C++ programs then fail to load.
  add_link_options(-Wl,-dead_strip_dylibs)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(CURL REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(audio2_stream REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
# sherpa_onnx_vendor gives the targets sherpa_onnx::cxx_api and sherpa_onnx::c_api
find_package(sherpa_onnx_vendor REQUIRED)

# The model catalog, and finding and downloading models
add_library(${PROJECT_NAME}_models STATIC src/ModelCatalog.cpp)
set_target_properties(${PROJECT_NAME}_models PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME}_models PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(${PROJECT_NAME}_models
  PUBLIC rclcpp::rclcpp
  PRIVATE audio2_stream::stt_engine ament_index_cpp::ament_index_cpp CURL::libcurl OpenSSL::Crypto
)

# What both engines do before they use ONNX Runtime
add_library(${PROJECT_NAME}_onnxruntime STATIC src/OnnxRuntime.cpp src/SchemaErrorFilter.cpp)
set_target_properties(${PROJECT_NAME}_onnxruntime PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME}_onnxruntime PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(${PROJECT_NAME}_onnxruntime
  PUBLIC rclcpp::rclcpp
  PRIVATE audio2_stream::stt_engine ament_index_cpp::ament_index_cpp
)

# The engines, without their plugin exports, so the tests can use them directly: speech
# recognition, then speech synthesis
add_library(${PROJECT_NAME}_engine STATIC src/SherpaSttEngine.cpp)
add_library(${PROJECT_NAME}_tts_engine STATIC src/SherpaTtsEngine.cpp)
set_target_properties(${PROJECT_NAME}_engine ${PROJECT_NAME}_tts_engine
  PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME}_engine PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_include_directories(${PROJECT_NAME}_tts_engine PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(${PROJECT_NAME}_engine
  PUBLIC audio2_stream::stt_engine rclcpp::rclcpp ${PROJECT_NAME}_models
  PRIVATE sherpa_onnx::cxx_api ${PROJECT_NAME}_onnxruntime
)
target_link_libraries(${PROJECT_NAME}_tts_engine
  PUBLIC audio2_stream::tts_engine rclcpp::rclcpp ${PROJECT_NAME}_models
  PRIVATE sherpa_onnx::cxx_api ${PROJECT_NAME}_onnxruntime
)
if(MSVC)
  # Windows ships an old onnxruntime.dll in System32, which it finds before sherpa_onnx_vendor's
  # on PATH, and sherpa-onnx cannot use. The engine loads sherpa_onnx_vendor's by its path before
  # its first call into sherpa-onnx (load_onnxruntime() in OnnxRuntime.cpp); for that to come
  # first, sherpa-onnx's DLL, and so the ones it needs, load at that call, not with the engine's
  # DLL or program. INTERFACE, as the options are for the DLL or program the engine is linked in.
  foreach(engine ${PROJECT_NAME}_engine ${PROJECT_NAME}_tts_engine)
    target_link_options(${engine} INTERFACE /DELAYLOAD:sherpa-onnx-cxx-api.dll)
    target_link_libraries(${engine} PRIVATE delayimp)
  endforeach()
endif()

# The engine plugin "sherpa"
add_library(${PROJECT_NAME} SHARED src/plugin.cpp)
target_link_libraries(${PROJECT_NAME} PRIVATE ${PROJECT_NAME}_engine pluginlib::pluginlib)
pluginlib_export_plugin_description_file(audio2_stream plugins.xml)

# The engine plugin "sherpa" for speech synthesis
add_library(${PROJECT_NAME}_tts SHARED src/tts_plugin.cpp)
target_link_libraries(${PROJECT_NAME}_tts PRIVATE ${PROJECT_NAME}_tts_engine pluginlib::pluginlib)
pluginlib_export_plugin_description_file(audio2_stream tts_plugins.xml)

# ONNX Runtime options the engine gives sherpa-onnx
install(FILES config/onnxruntime.config DESTINATION share/${PROJECT_NAME}/config)

install(TARGETS ${PROJECT_NAME} ${PROJECT_NAME}_tts
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin)

# Downloads models ahead of time: ros2 run audio2_sherpa_stt download_models
add_executable(download_models src/download_models.cpp)
target_link_libraries(download_models ${PROJECT_NAME}_models)
install(TARGETS download_models DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # The code is formatted for the uncrustify of newer distros, as in audio2_stream
  if("$ENV{ROS_DISTRO}" STREQUAL "humble")
    set(ament_cmake_uncrustify_FOUND TRUE)
  endif()
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  # The catalog, and downloading from a local HTTP server, without the network
  ament_add_gtest(test_model_catalog test/test_model_catalog.cpp)
  target_link_libraries(test_model_catalog ${PROJECT_NAME}_models OpenSSL::Crypto)
  if(WIN32)
    # Winsock, for the test HTTP server
    target_link_libraries(test_model_catalog ws2_32)
  endif()

  # Removing ONNX's "Schema error: " lines from std::cerr
  ament_add_gtest(test_schema_error_filter test/test_schema_error_filter.cpp)
  target_link_libraries(test_schema_error_filter ${PROJECT_NAME}_onnxruntime)

  # Transcription of a recording with the models sherpa_onnx_vendor installs; each model's
  # tests are skipped unless it was built with it in SHERPA_ONNX_VENDOR_MODELS
  ament_add_gtest(test_sherpa_engine test/test_sherpa_engine.cpp TIMEOUT 300)
  target_link_libraries(test_sherpa_engine
    ${PROJECT_NAME}_engine ${PROJECT_NAME}_models ament_index_cpp::ament_index_cpp)

  find_library(SNDFILE_LIBRARIES NAMES sndfile REQUIRED)
  target_link_libraries(test_sherpa_engine ${SNDFILE_LIBRARIES})
  # Its headers too, which are not in a default include directory everywhere (pixi on Windows)
  find_path(SNDFILE_INCLUDE_DIRS sndfile.h REQUIRED)
  target_include_directories(test_sherpa_engine SYSTEM PRIVATE ${SNDFILE_INCLUDE_DIRS})

  # Speech synthesis with the models sherpa_onnx_vendor installs; skipped unless it was built
  # with pocket-tts-en in SHERPA_ONNX_VENDOR_MODELS
  ament_add_gtest(test_sherpa_tts_engine test/test_sherpa_tts_engine.cpp TIMEOUT 300)
  target_link_libraries(test_sherpa_tts_engine ${PROJECT_NAME}_tts_engine ${PROJECT_NAME}_models)
endif()

ament_package()
