cmake_minimum_required(VERSION 3.20)
project(audio2_stream)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Default to C++20, needed for std::atomic with boost lockfree queue
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# The clang_tidy test (Linux only, below) reads the compilation database
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_srvs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
# Find sndfile library from debian package, it does not seem to have a CMake package
find_library(SNDFILE_LIBRARIES NAMES sndfile REQUIRED)
find_path(SNDFILE_INCLUDE_DIRS sndfile.h REQUIRED)
if(WIN32)
  # Keep windows.h (pulled in by curl) from defining min/max macros
  add_compile_definitions(NOMINMAX)
  # MSVC only defines M_PI and friends when asked
  add_compile_definitions(_USE_MATH_DEFINES)
elseif(APPLE)
  # Linking a message package's targets also links its Python bindings, which need symbols
  # from a Python interpreter. GNU ld drops unused libraries (--as-needed); ld64 keeps them
  # unless told to, and C++ programs then fail to load.
  add_link_options(-Wl,-dead_strip_dylibs)
else()
  find_package(ALSA REQUIRED)
endif()
find_package(Boost CONFIG REQUIRED)
find_package(audio2_stream_msgs REQUIRED)
find_package(CURL REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(pluginlib REQUIRED)
# SpeexDSP: echo cancellation, noise suppression and resampling of the echo reference
if(WIN32)
  # pkg-config on Windows also gives the private libraries of speexdsp.pc, among them the math
  # library (-lm), which MSVC does not have; find it directly instead
  find_library(SPEEXDSP_LIBRARY NAMES speexdsp REQUIRED)
  find_path(SPEEXDSP_INCLUDE_DIR speex/speex_echo.h REQUIRED)
  add_library(PkgConfig::SPEEXDSP UNKNOWN IMPORTED)
  set_target_properties(PkgConfig::SPEEXDSP PROPERTIES
    IMPORTED_LOCATION "${SPEEXDSP_LIBRARY}"
    INTERFACE_INCLUDE_DIRECTORIES "${SPEEXDSP_INCLUDE_DIR}")
else()
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(SPEEXDSP REQUIRED IMPORTED_TARGET speexdsp)
endif()

# Add all exported headers to include/<package_name> otherwise other packages cannot see it
# This makes headers available to other packages that depend on yours.
# Only headers for code compiled on this platform (see below) are installed; use
# make_default_device_proxy() rather than naming a backend class directly.
if(WIN32)
  set(UNBUILT_HEADERS AlsaProxyImpl.hpp CoreAudioProxyImpl.hpp)
elseif(APPLE)
  set(UNBUILT_HEADERS AlsaProxyImpl.hpp WasapiProxyImpl.hpp)
else()
  set(UNBUILT_HEADERS WasapiProxyImpl.hpp CoreAudioProxyImpl.hpp)
endif()
set(UNBUILT_HEADER_EXCLUDES)
foreach(header ${UNBUILT_HEADERS})
  list(APPEND UNBUILT_HEADER_EXCLUDES PATTERN ${header} EXCLUDE)
endforeach()
install(DIRECTORY include/ DESTINATION include ${UNBUILT_HEADER_EXCLUDES})
install(DIRECTORY templates/ DESTINATION share/${PROJECT_NAME}/templates)
install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch)

# 1. Define the shared library
# Add all source files of the library to add_library
add_library(
    ${PROJECT_NAME}
    SHARED
    src/lib/buffer_file.cpp
    src/lib/AudioStream.cpp
    src/lib/subprocess.cpp
    src/lib/TtsEngineRegistry.cpp
    src/lib/WorkerEngine.cpp
    src/lib/HttpTemplateEngine.cpp
    src/lib/http_request.cpp
    src/lib/curl_handles.cpp
    src/lib/EchoReference.cpp
    src/lib/EchoCanceller.cpp
    src/lib/AudioTransportRegistry.cpp
    src/lib/ChunkInput.cpp
    src/lib/ChunkEvent.cpp
    src/lib/ChunkSink.cpp
    src/lib/RosTransport.cpp
    src/lib/ChunkRecorder.cpp
    src/lib/chunk_codec.cpp
    src/lib/chunk_qos.cpp
    src/lib/SttEngineRegistry.cpp
    src/lib/SttStream.cpp
    src/lib/AudioConverter.cpp
    src/lib/HttpSttEngine.cpp
    src/lib/EnergyVoiceDetector.cpp
    src/lib/whisper_languages.cpp
)
# Selects dllexport in visibility_control.hpp while building the library; users get dllimport
target_compile_definitions(${PROJECT_NAME} PRIVATE "AUDIO2_STREAM_BUILDING_LIBRARY")
# Audio device backend; each defines make_default_device_proxy()
if(WIN32)
  target_sources(${PROJECT_NAME} PRIVATE src/lib/WasapiProxyImpl.cpp)
  target_link_libraries(${PROJECT_NAME} PRIVATE ole32)
elseif(APPLE)
  target_sources(${PROJECT_NAME} PRIVATE src/lib/CoreAudioProxyImpl.cpp)
  target_link_libraries(${PROJECT_NAME} PRIVATE
    "-framework AudioToolbox" "-framework CoreAudio" "-framework CoreFoundation")
else()
  target_sources(${PROJECT_NAME} PRIVATE src/lib/AlsaProxyImpl.cpp src/lib/alsaops.cpp)
  target_link_libraries(${PROJECT_NAME} PRIVATE ALSA::ALSA)
endif()

add_executable(audio2_play_remote_node src/audio2_play_remote_node.cpp)
add_executable(audio2_play_node src/audio2_play_node.cpp)
add_executable(audio2_capture_node src/audio2_capture_node.cpp)
# Play and capture in one process, with echo cancellation
add_executable(audio2_node src/audio2_node.cpp)
# Records streams from topics to sound files
add_executable(audio2_record_node src/audio2_record_node.cpp)
# Transcribes streams from a topic with a speech-to-text engine
add_executable(audio2_stt_node src/audio2_stt_node.cpp)
# Speaks text with a text-to-speech engine, sending the speech through an audio transport
add_executable(audio2_tts_node src/audio2_tts_node.cpp)
foreach(node audio2_play_node audio2_capture_node audio2_node audio2_record_node audio2_stt_node
  audio2_play_remote_node audio2_tts_node)
  # The node classes, in src/nodes
  target_include_directories(${node} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
  # The ~/shutdown service (src/nodes/shutdown_service.hpp), and /diagnostics
  # (src/nodes/node_diagnostics.hpp)
  target_link_libraries(${node} PRIVATE ${std_srvs_TARGETS} ${diagnostic_msgs_TARGETS})
endforeach()

target_link_libraries(audio2_stream
  PRIVATE
    ${SNDFILE_LIBRARIES}
    rclcpp::rclcpp
    ament_index_cpp::ament_index_cpp
    nlohmann_json::nlohmann_json
    CURL::libcurl
    pluginlib::pluginlib
    PkgConfig::SPEEXDSP
    ${audio2_stream_msgs_TARGETS}
)

target_include_directories(${PROJECT_NAME}
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)

target_link_libraries(audio2_play_remote_node
  PRIVATE
    ${PROJECT_NAME}
    ${SNDFILE_LIBRARIES}
    rclcpp::rclcpp
    ${audio2_stream_msgs_TARGETS}
)

# The nodes as composable components (src/components.cpp), for a component container:
# audio2_stream::PlayNode, CaptureNode, PlayRemoteNode, RecordNode, SttNode and TtsNode
add_library(${PROJECT_NAME}_components SHARED src/components.cpp)
target_include_directories(${PROJECT_NAME}_components PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(${PROJECT_NAME}_components
  PRIVATE
    ${PROJECT_NAME}
    ${SNDFILE_LIBRARIES}
    CURL::libcurl
    rclcpp::rclcpp
    rclcpp_action::rclcpp_action
    rclcpp_components::component
    ${std_srvs_TARGETS}
    ${diagnostic_msgs_TARGETS}
    ${audio2_stream_msgs_TARGETS}
)
rclcpp_components_register_nodes(${PROJECT_NAME}_components
  "audio2_stream::PlayNode"
  "audio2_stream::CaptureNode"
  "audio2_stream::PlayRemoteNode"
  "audio2_stream::RecordNode"
  "audio2_stream::SttNode"
  "audio2_stream::TtsNode")

target_link_libraries(audio2_play_node
  PRIVATE
    ${PROJECT_NAME}
    ${SNDFILE_LIBRARIES}
    CURL::libcurl
    rclcpp::rclcpp
    rclcpp_action::rclcpp_action
    ${audio2_stream_msgs_TARGETS}
)

target_link_libraries(audio2_capture_node
  PRIVATE
    ${PROJECT_NAME}
    ${SNDFILE_LIBRARIES}
    rclcpp::rclcpp
    ${audio2_stream_msgs_TARGETS}
)

target_link_libraries(audio2_record_node
  PRIVATE
    ${PROJECT_NAME}
    ${SNDFILE_LIBRARIES}
    rclcpp::rclcpp
    ${audio2_stream_msgs_TARGETS}
)

target_link_libraries(audio2_stt_node
  PRIVATE
    ${PROJECT_NAME}
    rclcpp::rclcpp
    ${audio2_stream_msgs_TARGETS}
)

target_link_libraries(audio2_tts_node
  PRIVATE
    ${PROJECT_NAME}
    ${SNDFILE_LIBRARIES}
    rclcpp::rclcpp
    ${audio2_stream_msgs_TARGETS}
)

target_link_libraries(audio2_node
  PRIVATE
    ${PROJECT_NAME}
    ${SNDFILE_LIBRARIES}
    CURL::libcurl
    rclcpp::rclcpp
    rclcpp_action::rclcpp_action
    ${audio2_stream_msgs_TARGETS}
)


# Interface for text-to-speech engine plugins (TtsEngine.hpp), exported for plugin packages
# as audio2_stream::tts_engine
add_library(tts_engine INTERFACE)
target_include_directories(tts_engine INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(tts_engine INTERFACE rclcpp::rclcpp)
# Interface for speech-to-text engine plugins (SttEngine.hpp), and for voice activity detector
# plugins (VoiceDetector.hpp) and the speech segmenter they feed (SpeechSegmenter.hpp), exported
# for plugin packages as audio2_stream::stt_engine
add_library(stt_engine INTERFACE)
target_include_directories(stt_engine INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(stt_engine INTERFACE rclcpp::rclcpp)
# Interface for audio transport plugins (AudioTransport.hpp, ChunkEvent.hpp), exported for plugin
# packages as audio2_stream::audio_transport
add_library(audio_transport INTERFACE)
target_include_directories(audio_transport INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(audio_transport INTERFACE rclcpp::rclcpp)
# The library (audio2_stream::audio2_stream) too, for packages that work with AudioChunk messages
# (such as audio2_audio_common): chunk_codec.hpp, chunk_qos.hpp, AudioConverter.hpp
install(TARGETS tts_engine stt_engine audio_transport ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin)
ament_export_targets(export_${PROJECT_NAME})
ament_export_dependencies(rclcpp audio2_stream_msgs)

# Python helper for text-to-speech workers (doc/tts_worker_protocol.md)
ament_python_install_package(audio2_stream_tts_worker)
# Python code shared by the text-to-speech packages: engines, workers and HTTP servers
ament_python_install_package(audio2_stream_tts)

# Built-in engine plugin "tone", which beeps in place of speech
add_library(${PROJECT_NAME}_tone_engine SHARED src/plugins/ToneEngine.cpp)
target_link_libraries(${PROJECT_NAME}_tone_engine PRIVATE tts_engine pluginlib::pluginlib)
# Built-in speech-to-text engine plugin "level", which reports bursts of sound in place of words
add_library(${PROJECT_NAME}_level_engine SHARED src/plugins/LevelSttEngine.cpp)
target_link_libraries(${PROJECT_NAME}_level_engine PRIVATE stt_engine pluginlib::pluginlib)
# Built-in audio transport plugin "memory", within one process, for tests
add_library(${PROJECT_NAME}_memory_transport SHARED src/plugins/MemoryTransport.cpp)
target_link_libraries(${PROJECT_NAME}_memory_transport PRIVATE audio_transport
  pluginlib::pluginlib)
pluginlib_export_plugin_description_file(${PROJECT_NAME} plugins.xml)

# Built-in text-to-speech engine plugin "flite", linked to Flite's library and voices. It is
# built when they are found (Debian and Ubuntu: flite1-dev, from apt_requirements.txt), and
# skipped otherwise: no macOS or Windows package provides the library.
find_path(FLITE_INCLUDE_DIR flite/flite.h)
find_library(FLITE_LIBRARY flite)
find_library(FLITE_USENGLISH_LIBRARY flite_usenglish)
find_library(FLITE_CMULEX_LIBRARY flite_cmulex)
set(FLITE_VOICE_LIBRARIES)
set(FLITE_VOICE_NAMES)
set(FLITE_VOICES_INC "")
foreach(voice slt kal kal16 awb rms)
  find_library(FLITE_VOICE_${voice}_LIBRARY flite_cmu_us_${voice})
  if(FLITE_VOICE_${voice}_LIBRARY)
    list(APPEND FLITE_VOICE_LIBRARIES ${FLITE_VOICE_${voice}_LIBRARY})
    list(APPEND FLITE_VOICE_NAMES ${voice})
    string(APPEND FLITE_VOICES_INC "AUDIO2_FLITE_VOICE(${voice})\n")
  endif()
endforeach()
if(FLITE_INCLUDE_DIR AND FLITE_LIBRARY AND FLITE_USENGLISH_LIBRARY AND FLITE_CMULEX_LIBRARY
    AND FLITE_VOICE_LIBRARIES)
  set(AUDIO2_STREAM_FLITE TRUE)
  # The voices found, for FliteEngine.cpp: one AUDIO2_FLITE_VOICE(name) line each
  file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/flite/flite_voices.inc.tmp "${FLITE_VOICES_INC}")
  configure_file(${CMAKE_CURRENT_BINARY_DIR}/flite/flite_voices.inc.tmp
    ${CMAKE_CURRENT_BINARY_DIR}/flite/flite_voices.inc COPYONLY)
  add_library(${PROJECT_NAME}_flite_engine SHARED src/plugins/FliteEngine.cpp)
  target_include_directories(${PROJECT_NAME}_flite_engine PRIVATE
    ${CMAKE_CURRENT_BINARY_DIR}/flite)
  target_include_directories(${PROJECT_NAME}_flite_engine SYSTEM PRIVATE ${FLITE_INCLUDE_DIR})
  # Voices before the language and lexicon libraries they use, and those before libflite
  target_link_libraries(${PROJECT_NAME}_flite_engine PRIVATE
    tts_engine
    pluginlib::pluginlib
    ${FLITE_VOICE_LIBRARIES}
    ${FLITE_USENGLISH_LIBRARY}
    ${FLITE_CMULEX_LIBRARY}
    ${FLITE_LIBRARY})
  pluginlib_export_plugin_description_file(${PROJECT_NAME} flite_plugins.xml)
  install(TARGETS ${PROJECT_NAME}_flite_engine
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin)
  message(STATUS "Building the flite text-to-speech engine, with voices: ${FLITE_VOICE_NAMES}")
else()
  set(AUDIO2_STREAM_FLITE FALSE)
  message(STATUS "Flite library not found (Debian and Ubuntu: flite1-dev): "
    "the flite text-to-speech engine is not built")
endif()

# Attach sndfile headers to the library (SYSTEM, propagated to everything linking it) rather
# than directory-wide. A directory-wide include of a shared prefix such as the pixi/conda
# Library/include would shadow the vendored gtest headers, which ament adds as SYSTEM.
target_include_directories(${PROJECT_NAME} SYSTEM PUBLIC ${SNDFILE_INCLUDE_DIRS})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # The code is formatted for the uncrustify of newer distros; Humble's older one formats some
  # constructs the other way, so skip the check there
  if("$ENV{ROS_DISTRO}" STREQUAL "humble")
    set(ament_cmake_uncrustify_FOUND TRUE)
  endif()
  list(APPEND AMENT_LINT_AUTO_FILE_EXCLUDE "include/inja/inja.hpp")
  # cppcheck still reads inja.hpp through #include, and refers to it by a path the exclude
  # above does not match, so also suppress it by pattern (cppcheck-only setting)
  set(ament_cmake_cppcheck_ADDITIONAL_EXCLUDE "*/inja/inja.hpp")
  # clang-tidy runs only on Linux, with the settings below rather than its lint hook's defaults
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_clang_tidy)
  # cpplint runs below, with a filter, rather than with its lint hook's defaults
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_cpplint)
  ament_lint_auto_find_test_dependencies()

  # cpplint, except runtime/int: the C types short and long are those of the APIs used
  # (libsndfile's sf_read_short, ALSA's and curl's long, the backends' delay_frames())
  find_package(ament_cmake_cpplint REQUIRED)
  ament_cpplint(FILTERS "-runtime/int" EXCLUDE "include/inja/inja.hpp")

  # clang-tidy, with the checks in the repository's .clang-tidy. ament_clang_tidy checks the
  # sources in the compilation database except those in test/, and the headers of include/ and
  # src/ (not the vendored include/inja). Not on Humble: its clang-tidy 14 reports a use after
  # free inside libsndfile 1.0.31's SndfileHandle, whose reference counting it loses track of.
  if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND NOT "$ENV{ROS_DISTRO}" STREQUAL "humble")
    find_package(ament_cmake_clang_tidy REQUIRED)
    cmake_host_system_information(RESULT clang_tidy_jobs QUERY NUMBER_OF_LOGICAL_CORES)
    ament_clang_tidy("${CMAKE_BINARY_DIR}/compile_commands.json"
      HEADER_FILTER ".*/audio2_stream/(include/audio2_stream|src)/.*"
      JOBS ${clang_tidy_jobs}
      TIMEOUT 900)
  endif()

  # Add GTest and GMock for unit testing
  find_package(ament_cmake_gtest REQUIRED)

  # Enable thread sanitizer for thread safety validation (unit tests only)
  # Note: ThreadSanitizer can cause issues in Docker/integration test environments
  #set(THREAD_SANITIZER_COMPILE_FLAGS "-fsanitize=thread" "-g" "-fno-omit-frame-pointer")
  #set(THREAD_SANITIZER_LINK_FLAGS "-fsanitize=thread")

  # Unit tests for AudioStream
  ament_add_gtest(test_audio_stream
    test/test_audio_stream.cpp
  )
  #target_compile_options(test_audio_stream PRIVATE ${THREAD_SANITIZER_COMPILE_FLAGS})
  #target_link_options(test_audio_stream PRIVATE ${THREAD_SANITIZER_LINK_FLAGS})
  target_link_libraries(test_audio_stream
    ${PROJECT_NAME}
    ${SNDFILE_LIBRARIES}
    rclcpp::rclcpp
    ${audio2_stream_msgs_TARGETS}
  )
  target_include_directories(test_audio_stream PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )

  # Echo cancellation: the echo reference and the SpeexDSP canceller
  ament_add_gtest(test_echo_cancel
    test/test_echo_reference.cpp
    test/test_echo_canceller.cpp
  )
  target_link_libraries(test_echo_cancel
    ${PROJECT_NAME}
    ${SNDFILE_LIBRARIES}
    rclcpp::rclcpp
    ${audio2_stream_msgs_TARGETS}
  )

  # Recording of AudioChunk streams to sound files
  ament_add_gtest(test_chunk_recorder
    test/test_chunk_recorder.cpp
  )
  target_link_libraries(test_chunk_recorder
    ${PROJECT_NAME}
    ${SNDFILE_LIBRARIES}
    rclcpp::rclcpp
    ${audio2_stream_msgs_TARGETS}
  )

  # Text-to-speech engine registry, and TtsSource with engines
  ament_add_gtest(test_tts_engine
    test/test_tts_engine.cpp
  )
  target_link_libraries(test_tts_engine
    ${PROJECT_NAME}
    ${SNDFILE_LIBRARIES}
    rclcpp::rclcpp
    ${audio2_stream_msgs_TARGETS}
  )
  if(AUDIO2_STREAM_FLITE)
    # Also test the flite engine plugin
    target_compile_definitions(test_tts_engine PRIVATE AUDIO2_STREAM_FLITE)
  endif()

  # The Python package shared by the text-to-speech packages (audio2_stream_tts)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_audio2_stream_tts test/python
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 120
  )

  # WorkerEngine and worker discovery, against a fake worker using the Python helper
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  ament_add_gtest(test_worker_engine
    test/test_worker_engine.cpp
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 120
  )
  target_include_directories(test_worker_engine PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src/lib)
  target_compile_definitions(test_worker_engine PRIVATE
    PYTHON_EXECUTABLE="${Python3_EXECUTABLE}"
    FAKE_TTS_WORKER="${CMAKE_CURRENT_SOURCE_DIR}/test/integration/fake_tts_worker.py")
  target_link_libraries(test_worker_engine
    ${PROJECT_NAME}
    ${SNDFILE_LIBRARIES}
    rclcpp::rclcpp
    ament_index_cpp::ament_index_cpp
    nlohmann_json::nlohmann_json
    Boost::boost
    ${audio2_stream_msgs_TARGETS}
  )

  # Speech-to-text: the engine registry, SttStream, and the level plugin
  ament_add_gtest(test_stt_engine
    test/test_stt_engine.cpp
    TIMEOUT 60
  )
  target_link_libraries(test_stt_engine
    ${PROJECT_NAME}
    ${SNDFILE_LIBRARIES}
    rclcpp::rclcpp
    ${audio2_stream_msgs_TARGETS}
  )

  # Audio transports: the registry, the memory plugin, and ChunkSink
  ament_add_gtest(test_audio_transport
    test/test_audio_transport.cpp
    TIMEOUT 60
  )
  target_link_libraries(test_audio_transport
    ${PROJECT_NAME}
    ${SNDFILE_LIBRARIES}
    rclcpp::rclcpp
    ${audio2_stream_msgs_TARGETS}
  )

  # The HTTP template text-to-speech engine
  ament_add_gtest(test_http_template_engine
    test/test_http_template_engine.cpp
    TIMEOUT 60
  )
  target_include_directories(test_http_template_engine PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src/lib)
  target_link_libraries(test_http_template_engine
    ${PROJECT_NAME}
    ${SNDFILE_LIBRARIES}
    rclcpp::rclcpp
    # Boost.Asio, for a fake HTTP server
    Boost::boost
    ${audio2_stream_msgs_TARGETS}
  )

  # Speech segmentation, from made-up probabilities
  ament_add_gtest(test_speech_segmenter
    test/test_speech_segmenter.cpp
  )
  target_include_directories(test_speech_segmenter PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)

  # The HTTP template speech-to-text engine, and the energy voice activity detector
  ament_add_gtest(test_http_stt_engine
    test/test_http_stt_engine.cpp
    TIMEOUT 60
  )
  target_include_directories(test_http_stt_engine PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src/lib)
  target_link_libraries(test_http_stt_engine
    ${PROJECT_NAME}
    rclcpp::rclcpp
    # Boost.Asio, for a fake HTTP server
    Boost::boost
    ${audio2_stream_msgs_TARGETS}
  )

  # Stream handle (StreamHeader.handle) policy
  ament_add_gtest(test_stream_policy
    test/test_stream_policy.cpp
  )
  target_link_libraries(test_stream_policy
    ${PROJECT_NAME}
    ${SNDFILE_LIBRARIES}
    rclcpp::rclcpp
    ${audio2_stream_msgs_TARGETS}
  )
  target_include_directories(test_stream_policy PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )

  # Round trip through the in-memory sound file encoding used for AudioChunk messages
  ament_add_gtest(test_audio_chunk_codec
    test/test_audio_chunk_codec.cpp
  )
  target_link_libraries(test_audio_chunk_codec
    ${PROJECT_NAME}
    ${SNDFILE_LIBRARIES}
    rclcpp::rclcpp
    ${audio2_stream_msgs_TARGETS}
  )

  # Unit tests for run_process. It is internal to the library (not exported), so compile it in.
  ament_add_gtest(test_subprocess
    test/test_subprocess.cpp
    src/lib/subprocess.cpp
  )
  target_include_directories(test_subprocess PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src/lib
    ${CMAKE_CURRENT_SOURCE_DIR}/include)
  # Compiled in, so its classes are defined here rather than imported from the library
  target_compile_definitions(test_subprocess PRIVATE "AUDIO2_STREAM_BUILDING_LIBRARY")
  if(WIN32)
    # Child program for the Windows run_process tests, standing in for cat, echo and sh
    add_executable(subprocess_helper test/subprocess_helper.cpp)
    add_dependencies(test_subprocess subprocess_helper)
    target_compile_definitions(test_subprocess PRIVATE
      SUBPROCESS_HELPER="$<TARGET_FILE:subprocess_helper>")
  endif()

  # Unit tests for DeviceSink/DeviceSource against the platform audio backend
  ament_add_gtest(test_device_terminal
    test/test_device_terminal.cpp
  )
  #target_compile_options(test_device_terminal PRIVATE ${THREAD_SANITIZER_COMPILE_FLAGS})
  #target_link_options(test_device_terminal PRIVATE ${THREAD_SANITIZER_LINK_FLAGS})
  target_link_libraries(test_device_terminal
    ${PROJECT_NAME}
    ${SNDFILE_LIBRARIES}
    rclcpp::rclcpp
    ${audio2_stream_msgs_TARGETS}
  )
  target_include_directories(test_device_terminal PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )

  if(WIN32)
    # Unit tests for the WASAPI backend
    ament_add_gtest(test_wasapi
      test/test_wasapi.cpp
    )
    target_link_libraries(test_wasapi
      ${PROJECT_NAME}
      rclcpp::rclcpp
      ${audio2_stream_msgs_TARGETS}
    )
    target_include_directories(test_wasapi PUBLIC
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
      $<INSTALL_INTERFACE:include>
    )
  elseif(APPLE)
    # Unit tests for the Core Audio backend
    ament_add_gtest(test_coreaudio
      test/test_coreaudio.cpp
    )
    target_link_libraries(test_coreaudio
      ${PROJECT_NAME}
      rclcpp::rclcpp
      ${audio2_stream_msgs_TARGETS}
    )
    target_include_directories(test_coreaudio PUBLIC
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
      $<INSTALL_INTERFACE:include>
    )
  endif()

  # Integration tests using launch_testing
  find_package(launch_testing_ament_cmake REQUIRED)
  set(LAUNCH_TEST_LIBRARY_DIRS)
  if(APPLE)
    # rclpy loads the message packages' type support libraries by name, through
    # DYLD_LIBRARY_PATH. colcon cannot pass that on: macOS removes DYLD_* variables when it
    # runs the setup scripts through /bin/sh. Have the test runner set it instead.
    get_filename_component(AUDIO2_STREAM_MSGS_LIB_DIR
      "${audio2_stream_msgs_DIR}/../../../lib" ABSOLUTE)
    set(LAUNCH_TEST_LIBRARY_DIRS APPEND_LIBRARY_DIRS ${AUDIO2_STREAM_MSGS_LIB_DIR})
  endif()

  # Add integration test for audio2_play_node
  add_launch_test(
    test/integration/launch/test_audio2_play_node.launch.py
    TARGET test_audio2_play_node_integration
    TIMEOUT 60
    ${LAUNCH_TEST_LIBRARY_DIRS}
  )

  # Integration test for audio2_stt_node, with the level engine
  add_launch_test(
    test/integration/launch/test_audio2_stt_node.launch.py
    TARGET test_audio2_stt_node_integration
    TIMEOUT 60
    ${LAUNCH_TEST_LIBRARY_DIRS}
  )

  # Integration test for audio2_stt_node with an HTTP template provider, against a stand-in
  # transcription server
  add_launch_test(
    test/integration/launch/test_audio2_stt_http.launch.py
    TARGET test_audio2_stt_http_integration
    TIMEOUT 60
    ${LAUNCH_TEST_LIBRARY_DIRS}
  )

  # Integration test for audio2_record_node
  add_launch_test(
    test/integration/launch/test_audio2_record_node.launch.py
    TARGET test_audio2_record_node_integration
    TIMEOUT 60
    ${LAUNCH_TEST_LIBRARY_DIRS}
  )

  # Integration test for audio2_tts_node, with the tone engine
  add_launch_test(
    test/integration/launch/test_audio2_tts_node.launch.py
    TARGET test_audio2_tts_node_integration
    TIMEOUT 60
    ${LAUNCH_TEST_LIBRARY_DIRS}
  )

  # Integration test of the nodes as components in one container
  add_launch_test(
    test/integration/launch/test_audio2_components.launch.py
    TARGET test_audio2_components_integration
    TIMEOUT 90
    ${LAUNCH_TEST_LIBRARY_DIRS}
  )
endif()

install(TARGETS
  ${PROJECT_NAME}_components
  ${PROJECT_NAME}_tone_engine
  ${PROJECT_NAME}_level_engine
  ${PROJECT_NAME}_memory_transport
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin)

install(TARGETS
  audio2_play_remote_node
  audio2_play_node
  audio2_capture_node
  audio2_node
  audio2_record_node
  audio2_stt_node
  audio2_tts_node
  DESTINATION lib/${PROJECT_NAME})

ament_package()
