cmake_minimum_required(VERSION 3.20)
project(sherpa_onnx_vendor NONE)

find_package(ament_cmake REQUIRED)

include(ExternalProject)

# sherpa-onnx, pinned to a release
set(SHERPA_ONNX_GIT_URL "https://github.com/k2-fsa/sherpa-onnx.git")
set(SHERPA_ONNX_GIT_TAG "38016c6e0622e90bf417c35e8b47e0eb805af417")  # v2.0.3

option(SHERPA_ONNX_VENDOR_GPU
  "Build sherpa-onnx with ONNX Runtime for CUDA (SHERPA_ONNX_ENABLE_GPU); needs CUDA and cuDNN to run"
  OFF)
# Use the ONNX Runtime installed on the computer (Debian and Ubuntu: libonnxruntime-dev), if
# sherpa-onnx finds one, rather than downloading one. Without one it downloads as before. On by
# default on Linux only: on Windows, audio2_sherpa_stt loads the onnxruntime.dll that this
# package installs by its path, and the Mac has not been tried with an installed one.
set(SHERPA_ONNX_VENDOR_SYSTEM_ONNXRUNTIME_DEFAULT OFF)
if(CMAKE_HOST_SYSTEM_NAME STREQUAL "Linux")
  set(SHERPA_ONNX_VENDOR_SYSTEM_ONNXRUNTIME_DEFAULT ON)
endif()
option(SHERPA_ONNX_VENDOR_SYSTEM_ONNXRUNTIME
  "Use an installed ONNX Runtime (Debian and Ubuntu: libonnxruntime-dev) when sherpa-onnx finds one, rather than downloading one"
  ${SHERPA_ONNX_VENDOR_SYSTEM_ONNXRUNTIME_DEFAULT})
# Models to download at build time, check and install, such as "moonshine-tiny-en;zipformer-en"
# (names from models.txt.in). Empty, audio2_sherpa_stt downloads every model, the default ones
# included, when it is first used, so this package carries no model. With any, the Silero
# voice activity detector and a sample recording are installed too, and the first speech
# recognition model named is then the speech recognition engine's default. A speech synthesis
# model, such as pocket-tts-en, is installed with its voices.
set(SHERPA_ONNX_VENDOR_MODELS "" CACHE STRING
  "Models to install, separated by ';', such as moonshine-tiny-en;zipformer-en")

set(SHERPA_ONNX_STAGING_DIR "${CMAKE_CURRENT_BINARY_DIR}/staging")

# On Windows, build upstream in a short directory. Its dependencies are fetched with
# FetchContent into nested sub-builds whose paths, under the default
# sherpa_onnx_upstream-prefix/src/sherpa_onnx_upstream-build, exceed MSBuild's 260 character
# limit.
set(SHERPA_ONNX_DIR_ARGS)
if(WIN32)
  set(SHERPA_ONNX_DIR_ARGS BINARY_DIR "${CMAKE_CURRENT_BINARY_DIR}/b")
endif()

# Upstream builds with CMake. It is built and installed into a staging directory; the install()
# rules below copy that into the install space. ament_vendor() would do the same, but is not
# available on every distribution this repository supports.
#
# Only the C and C++ APIs are built, as shared libraries, of speech recognition and
# text-to-speech. sherpa-onnx's text-to-speech has used no espeak-ng (GPL) since v2.0.0: voices
# that need phonemes, such as Piper's, are given them by the caller or a lexicon. sherpa-onnx's
# configuration downloads its dependencies. With SHERPA_ONNX_VENDOR_SYSTEM_ONNXRUNTIME (above),
# it first looks for an installed ONNX Runtime (headers in include/onnxruntime), and links to
# that; otherwise, or if there is none, it downloads a prebuilt one (1.28.2 for v2.0.3, the
# version it was tested with), which is installed next to its libraries. Ubuntu 26.04's 1.23.2
# passes audio2_sherpa_stt's tests with every model in the catalog. The libraries find each
# other through their RPATH ($ORIGIN). Windows has no RPATH, and finds the old onnxruntime.dll it ships in
# System32 before this one on PATH: see the README for what users of the libraries do there.
# sherpa-onnx picks the ONNX Runtime for Windows by CMAKE_VS_PLATFORM_NAME, which CMake sets
# only for Visual Studio generators. With another, such as Ninja, give it for 64-bit x86. (This
# project enables no language, so CMAKE_SIZEOF_VOID_P is not known here.)
set(SHERPA_ONNX_PLATFORM_ARGS "")
if(WIN32 AND NOT CMAKE_GENERATOR MATCHES "^Visual Studio" AND
  CMAKE_SYSTEM_PROCESSOR MATCHES "^(AMD64|x86_64)$")
  set(SHERPA_ONNX_PLATFORM_ARGS -DCMAKE_VS_PLATFORM_NAME=x64)
endif()

externalproject_add(sherpa_onnx_upstream
  GIT_REPOSITORY "${SHERPA_ONNX_GIT_URL}"
  GIT_TAG "${SHERPA_ONNX_GIT_TAG}"
  GIT_SHALLOW FALSE
  # Do not contact the remote again once the pinned commit has been fetched
  UPDATE_DISCONNECTED TRUE
  # git's progress messages ("Cloning into ...", "HEAD is now at ...") go to logs in the
  # build directory rather than colcon's stderr; a failing step still prints its log
  LOG_DOWNLOAD TRUE
  LOG_UPDATE TRUE
  LOG_OUTPUT_ON_FAILURE TRUE
  ${SHERPA_ONNX_DIR_ARGS}
  CMAKE_ARGS
    -DCMAKE_BUILD_TYPE=Release
    -DCMAKE_INSTALL_PREFIX=${SHERPA_ONNX_STAGING_DIR}
    -DBUILD_SHARED_LIBS=ON
    -DSHERPA_ONNX_ENABLE_C_API=ON
    -DSHERPA_ONNX_ENABLE_PYTHON=OFF
    -DSHERPA_ONNX_ENABLE_TESTS=OFF
    -DSHERPA_ONNX_ENABLE_CHECK=OFF
    -DSHERPA_ONNX_ENABLE_PORTAUDIO=OFF
    -DSHERPA_ONNX_ENABLE_WEBSOCKET=OFF
    -DSHERPA_ONNX_ENABLE_BINARY=OFF
    -DSHERPA_ONNX_BUILD_C_API_EXAMPLES=OFF
    -DSHERPA_ONNX_ENABLE_TTS=ON
    -DSHERPA_ONNX_ENABLE_SPEAKER_DIARIZATION=OFF
    -DSHERPA_ONNX_ENABLE_JNI=OFF
    -DSHERPA_ONNX_USE_PRE_INSTALLED_ONNXRUNTIME_IF_AVAILABLE=${SHERPA_ONNX_VENDOR_SYSTEM_ONNXRUNTIME}
    -DSHERPA_ONNX_ENABLE_GPU=${SHERPA_ONNX_VENDOR_GPU}
    ${SHERPA_ONNX_PLATFORM_ARGS}
)
externalproject_get_property(sherpa_onnx_upstream SOURCE_DIR)

# The catalog of models audio2_sherpa_stt knows by name, with where each comes from
set(SHERPA_ONNX_MODEL_DIR "${CMAKE_CURRENT_BINARY_DIR}/models")

# Download url to path unless it is already there, with the right hash
function(download_file url path expected)
  set(hash "")
  if(EXISTS "${path}")
    file(SHA256 "${path}" hash)
  endif()
  if(NOT hash STREQUAL expected)
    message(STATUS "Downloading ${url}")
    file(DOWNLOAD "${url}" "${path}"
      EXPECTED_HASH "SHA256=${expected}"
      TLS_VERIFY ON
      STATUS status)
    list(GET status 0 code)
    if(NOT code EQUAL 0)
      list(GET status 1 message)
      message(FATAL_ERROR "Cannot download ${url}: ${message}")
    endif()
  endif()
endfunction()

# Download the files of model name, as models.txt.in lists them, into
# ${SHERPA_ONNX_MODEL_DIR}/name, its voices in voices/VOICE.wav. Sets ${name}_KIND in the
# caller to the model's kind.
function(download_model name)
  file(STRINGS "${CMAKE_CURRENT_SOURCE_DIR}/models.txt.in" lines)
  set(current "")
  set(url "")
  set(found FALSE)
  foreach(line IN LISTS lines)
    string(STRIP "${line}" line)
    if(line MATCHES "^model[ \t]+([^ \t]+)[ \t]+([^ \t]+)")
      set(current "${CMAKE_MATCH_1}")
      if(current STREQUAL name)
        set(found TRUE)
        set(${name}_KIND "${CMAKE_MATCH_2}" PARENT_SCOPE)
      endif()
    elseif(current STREQUAL name AND line MATCHES "^url[ \t]+([^ \t]+)$")
      set(url "${CMAKE_MATCH_1}")
    elseif(current STREQUAL name AND
      line MATCHES "^file[ \t]+[^ \t]+[ \t]+([^ \t]+)[ \t]+([0-9a-f]+)[ \t]+[0-9]+$")
      if(url STREQUAL "")
        message(FATAL_ERROR "Model ${name} in models.txt.in gives a file before its url")
      endif()
      download_file("${url}/${CMAKE_MATCH_1}" "${SHERPA_ONNX_MODEL_DIR}/${name}/${CMAKE_MATCH_1}"
        "${CMAKE_MATCH_2}")
    elseif(current STREQUAL name AND
      line MATCHES "^voice[ \t]+([^ \t]+)[ \t]+([^ \t]+)[ \t]+([0-9a-f]+)[ \t]+[0-9]+$")
      download_file("${CMAKE_MATCH_2}" "${SHERPA_ONNX_MODEL_DIR}/${name}/voices/${CMAKE_MATCH_1}.wav"
        "${CMAKE_MATCH_3}")
    endif()
  endforeach()
  if(NOT found)
    message(FATAL_ERROR "There is no model ${name} (SHERPA_ONNX_VENDOR_MODELS) in models.txt.in")
  endif()
endfunction()

set(SHERPA_ONNX_DEFAULT_LINE "")
set(installed_models "")
if(NOT SHERPA_ONNX_VENDOR_MODELS STREQUAL "")
  set(installed_models ${SHERPA_ONNX_VENDOR_MODELS})
  if(NOT "silero-vad" IN_LIST installed_models)
    list(APPEND installed_models silero-vad)
  endif()
  # Only the chosen models are installed: forget those chosen before
  file(GLOB previous LIST_DIRECTORIES TRUE "${SHERPA_ONNX_MODEL_DIR}/*")
  foreach(folder ${previous})
    get_filename_component(name "${folder}" NAME)
    if(NOT name IN_LIST installed_models)
      file(REMOVE_RECURSE "${folder}")
    endif()
  endforeach()
  foreach(name ${installed_models})
    if(NOT name MATCHES "^[A-Za-z0-9._-]+$")
      message(FATAL_ERROR "SHERPA_ONNX_VENDOR_MODELS must be model names, such as zipformer-en")
    endif()
    download_model("${name}")
    # The default speech recognition model: the first named, less speech synthesis models
    if(SHERPA_ONNX_DEFAULT_LINE STREQUAL "" AND name IN_LIST SHERPA_ONNX_VENDOR_MODELS AND
      NOT ${name}_KIND MATCHES "^(tts|vad)-")
      set(SHERPA_ONNX_DEFAULT_LINE "default ${name}")
    endif()
  endforeach()
  # A recording of speech, for tests: LibriSpeech 1089-134686-0000, from the sherpa-onnx
  # Moonshine repository: "After early nightfall the yellow lamps would light up here and there
  # the squalid quarter of the brothels"
  download_file(
    "https://huggingface.co/csukuangfj/sherpa-onnx-moonshine-tiny-en-int8/resolve/bf2b762c076d8ea61e2af0b3851c9564fb77552e/test_wavs/0.wav"
    "${CMAKE_CURRENT_BINARY_DIR}/samples/librispeech-1089-134686-0000.wav"
    "6bc58a4efdf20daac252b6b1502632601a71efe0308f6757dc1eda34891a7e4f")
endif()
configure_file(models.txt.in models.txt @ONLY)

# The libraries and their headers (include/sherpa-onnx/c-api), less the pkg-config file.
# sherpa_onnx_vendor-extras.cmake gives targets for them downstream.
install(
  DIRECTORY "${SHERPA_ONNX_STAGING_DIR}/"
  DESTINATION "."
  USE_SOURCE_PERMISSIONS
  PATTERN "bin" EXCLUDE
  PATTERN "*.pc" EXCLUDE
  PATTERN "*.dll" EXCLUDE
)
if(WIN32)
  # Windows finds DLLs on PATH, which has bin but not lib. Upstream installs its own DLLs in lib
  # and ONNX Runtime's in both; lib keeps only the import libraries (.lib).
  install(
    DIRECTORY "${SHERPA_ONNX_STAGING_DIR}/bin/" "${SHERPA_ONNX_STAGING_DIR}/lib/"
    DESTINATION "bin"
    FILES_MATCHING PATTERN "*.dll"
  )
endif()

if(installed_models)
  # The models, so that they need not be downloaded at run time, each in a folder of its name
  install(
    DIRECTORY "${SHERPA_ONNX_MODEL_DIR}/"
    DESTINATION "share/${PROJECT_NAME}/models"
  )
  install(
    DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/samples/"
    DESTINATION "share/${PROJECT_NAME}/samples"
  )
endif()

# The catalog of models, for audio2_sherpa_stt, and the vocabulary its Zipformer models name
# (bpe_vocab) for hotwords: the tokens and scores of their LibriSpeech BPE model, which their
# downloads do not include
install(
  FILES "${CMAKE_CURRENT_BINARY_DIR}/models.txt"
  DESTINATION "share/${PROJECT_NAME}"
)
install(
  DIRECTORY vocab/
  DESTINATION "share/${PROJECT_NAME}/vocab"
)

install(
  FILES "${SOURCE_DIR}/LICENSE"
  DESTINATION "share/${PROJECT_NAME}"
  RENAME "LICENSE.sherpa-onnx"
)

# The licenses of the models in the catalog, and of the sample recording
install(
  DIRECTORY licenses/
  DESTINATION "share/${PROJECT_NAME}"
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # The vocabulary and catalog are not source files with copyright notices
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  # That the libraries include text-to-speech, linked from the staging directory. On Linux only:
  # elsewhere the libraries' names, and on Windows the loading of onnxruntime.dll, differ.
  if(CMAKE_HOST_SYSTEM_NAME STREQUAL "Linux")
    enable_language(CXX)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(test_tts_api test/test_tts_api.cpp)
    add_dependencies(test_tts_api sherpa_onnx_upstream)
    target_include_directories(test_tts_api PRIVATE "${SHERPA_ONNX_STAGING_DIR}/include")
    target_link_libraries(test_tts_api
      "${SHERPA_ONNX_STAGING_DIR}/lib/libsherpa-onnx-cxx-api.so"
      "${SHERPA_ONNX_STAGING_DIR}/lib/libsherpa-onnx-c-api.so")
  endif()
endif()

ament_package(CONFIG_EXTRAS sherpa_onnx_vendor-extras.cmake)
