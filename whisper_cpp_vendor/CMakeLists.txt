cmake_minimum_required(VERSION 3.20)
project(whisper_cpp_vendor NONE)

find_package(ament_cmake REQUIRED)

include(ExternalProject)

# whisper.cpp, pinned to a release. v1.9 has the streaming voice activity detection
# (whisper_vad_detect_speech_no_reset) that audio2_whisper_stt uses.
set(WHISPER_GIT_URL "https://github.com/ggml-org/whisper.cpp.git")
set(WHISPER_GIT_TAG "96ec4d9823e9d0211944172da35f9f29134af990")  # v1.9.6

option(WHISPER_VENDOR_NATIVE
  "Optimize whisper.cpp for this computer's CPU (GGML_NATIVE). Turn off to build for others." ON)
option(WHISPER_VENDOR_CUDA "Build whisper.cpp with CUDA (GGML_CUDA); needs the CUDA toolkit" OFF)
# Models to download and install, as whisper.cpp names them (ggml-NAME.bin): any in models.txt.
# audio2_whisper_stt downloads others when they are first used.
set(WHISPER_VENDOR_MODELS "base.en" CACHE STRING
  "Whisper models to install, separated by semicolons, such as tiny.en;base.en;small.en (see models.txt)")

set(WHISPER_STAGING_DIR "${CMAKE_CURRENT_BINARY_DIR}/staging")

# Where the installed libraries look for the libraries they need: next to themselves, and with
# CUDA, in the toolkit's library directory too. libggml-cuda needs the CUDA runtime and cuBLAS,
# which are not always where the loader looks (a toolkit not listed in /etc/ld.so.conf.d, as in
# a tarball install or a container). Entries are separated by |, the LIST_SEPARATOR below.
set(WHISPER_RPATH "$ORIGIN")
if(WHISPER_VENDOR_CUDA)
  find_package(CUDAToolkit REQUIRED)
  string(APPEND WHISPER_RPATH "|${CUDAToolkit_LIBRARY_DIR}")
endif()

# Upstream builds with CMake. It is built and installed into a staging directory; the install()
# rules below copy that into the install space. ament_vendor() would do the same, but is not
# available on every distribution this repository supports.
externalproject_add(whisper_upstream
  GIT_REPOSITORY "${WHISPER_GIT_URL}"
  GIT_TAG "${WHISPER_GIT_TAG}"
  GIT_SHALLOW FALSE
  # Do not contact the remote again once the pinned commit has been fetched
  UPDATE_DISCONNECTED TRUE
  LIST_SEPARATOR |
  CMAKE_ARGS
    -DCMAKE_BUILD_TYPE=Release
    -DCMAKE_INSTALL_PREFIX=${WHISPER_STAGING_DIR}
    -DCMAKE_INSTALL_LIBDIR=lib
    -DCMAKE_INSTALL_RPATH=${WHISPER_RPATH}
    -DBUILD_SHARED_LIBS=ON
    -DWHISPER_BUILD_EXAMPLES=OFF
    -DWHISPER_BUILD_TESTS=OFF
    -DWHISPER_BUILD_SERVER=OFF
    -DGGML_NATIVE=${WHISPER_VENDOR_NATIVE}
    -DGGML_CUDA=${WHISPER_VENDOR_CUDA}
)
externalproject_get_property(whisper_upstream SOURCE_DIR)

# The models that can be installed, with where each is downloaded from and its hash: lines of
# "url URL" (for the models after it) and "NAME SHA256 SIZE". audio2_whisper_stt reads the same
# file, installed below, to download models.
set(WHISPER_MODEL_LIST "${CMAKE_CURRENT_SOURCE_DIR}/models.txt")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${WHISPER_MODEL_LIST}")
file(STRINGS "${WHISPER_MODEL_LIST}" model_lines REGEX "^[^#]")
set(url "")
foreach(line ${model_lines})
  string(REGEX MATCHALL "[^ \t]+" fields "${line}")
  list(LENGTH fields count)
  list(GET fields 0 first)
  if(first STREQUAL "url" AND count EQUAL 2)
    list(GET fields 1 url)
  elseif(count EQUAL 3 AND NOT url STREQUAL "")
    list(GET fields 1 WHISPER_MODEL_${first}_HASH)
    set(WHISPER_MODEL_${first}_URL "${url}/ggml-${first}.bin")
  else()
    message(FATAL_ERROR "Malformed line in ${WHISPER_MODEL_LIST}: ${line}")
  endif()
endforeach()
# The voice activity detection model, which audio2_whisper_stt always needs
set(WHISPER_VAD_MODEL "silero-v6.2.0")

set(WHISPER_MODEL_DIR "${CMAKE_CURRENT_BINARY_DIR}/models")

# Download url to path unless it is already there, with the right hash
function(download_model url path expected)
  set(hash "")
  if(EXISTS "${path}")
    file(SHA256 "${path}" hash)
  endif()
  if(NOT hash STREQUAL expected)
    get_filename_component(name "${path}" NAME)
    message(STATUS "Downloading whisper.cpp model ${name}")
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

foreach(model ${WHISPER_VENDOR_MODELS} ${WHISPER_VAD_MODEL})
  if(NOT DEFINED WHISPER_MODEL_${model}_HASH)
    message(FATAL_ERROR "Unknown whisper model ${model} in WHISPER_VENDOR_MODELS: see models.txt")
  endif()
  download_model("${WHISPER_MODEL_${model}_URL}" "${WHISPER_MODEL_DIR}/ggml-${model}.bin"
    "${WHISPER_MODEL_${model}_HASH}")
endforeach()

# The library, its headers, and its CMake package configuration (find_package(whisper)), less
# the pkg-config files and any programs
install(
  DIRECTORY "${WHISPER_STAGING_DIR}/"
  DESTINATION "."
  USE_SOURCE_PERMISSIONS
  PATTERN "bin" EXCLUDE
  PATTERN "pkgconfig" EXCLUDE
)

# The models, so that they need not be downloaded at run time
install(
  DIRECTORY "${WHISPER_MODEL_DIR}/"
  DESTINATION "share/${PROJECT_NAME}/models"
)

# The list of models, for audio2_whisper_stt to download others
install(
  FILES models.txt
  DESTINATION "share/${PROJECT_NAME}"
)

# A sample recording, for tests
install(
  FILES "${SOURCE_DIR}/samples/jfk.wav"
  DESTINATION "share/${PROJECT_NAME}/samples"
)

install(
  FILES "${SOURCE_DIR}/LICENSE"
  DESTINATION "share/${PROJECT_NAME}"
  RENAME "LICENSE.whisper.cpp"
)

# The licenses of the models installed: OpenAI's Whisper weights, which the ggml models convert,
# and the Silero voice activity detector. Both MIT
install(
  FILES licenses/LICENSE.whisper-models licenses/LICENSE.silero-vad
  DESTINATION "share/${PROJECT_NAME}"
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # This package has no source files of its own to check for copyright notices
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
