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
# Off, audio2_whisper_stt downloads every model, the default ones included, when it is first
# used, so this package carries no model.
option(WHISPER_VENDOR_INSTALL_MODELS
  "Download a Whisper model (WHISPER_VENDOR_MODEL) and the Silero VAD model at build time, and install them"
  OFF)
# The Whisper model WHISPER_VENDOR_INSTALL_MODELS installs, which audio2_whisper_stt then uses by
# default
set(WHISPER_VENDOR_MODEL "base.en" CACHE STRING
  "Whisper model to install with WHISPER_VENDOR_INSTALL_MODELS, such as small.en (ggml-NAME.bin)")

set(WHISPER_STAGING_DIR "${CMAKE_CURRENT_BINARY_DIR}/staging")

# Where the installed libraries and whisper-server look for the libraries they need: next to
# themselves (the libraries, in lib), one folder up (whisper-server, in lib/whisper_cpp_vendor),
# in ../lib (whisper-server in the staging bin, which a symlink install links to), and with
# CUDA, in the toolkit's library directory too. libggml-cuda needs the CUDA runtime and cuBLAS,
# which are not always where the loader looks (a toolkit not listed in /etc/ld.so.conf.d, as in
# a tarball install or a container). Entries are separated by |, the LIST_SEPARATOR below.
# Windows has no rpath, and a list there splits the configure command of the Visual Studio
# generator, so it gets one entry.
if(WIN32)
  set(WHISPER_RPATH "$ORIGIN")
elseif(APPLE)
  set(WHISPER_RPATH "@loader_path|@loader_path/..|@loader_path/../lib")
else()
  set(WHISPER_RPATH "$ORIGIN|$ORIGIN/..|$ORIGIN/../lib")
endif()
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
  # git's progress messages ("Cloning into ...", "HEAD is now at ...") go to logs in the
  # build directory rather than colcon's stderr; a failing step still prints its log
  LOG_DOWNLOAD TRUE
  LOG_UPDATE TRUE
  LOG_OUTPUT_ON_FAILURE TRUE
  LIST_SEPARATOR |
  CMAKE_ARGS
    -DCMAKE_BUILD_TYPE=Release
    -DCMAKE_INSTALL_PREFIX=${WHISPER_STAGING_DIR}
    -DCMAKE_INSTALL_LIBDIR=lib
    -DCMAKE_INSTALL_RPATH=${WHISPER_RPATH}
    -DBUILD_SHARED_LIBS=ON
    # The examples, for whisper-server, an HTTP transcription server (the others are built
    # too, but not installed)
    -DWHISPER_BUILD_EXAMPLES=ON
    -DWHISPER_BUILD_TESTS=OFF
    -DWHISPER_BUILD_SERVER=ON
    -DGGML_NATIVE=${WHISPER_VENDOR_NATIVE}
    -DGGML_CUDA=${WHISPER_VENDOR_CUDA}
)
externalproject_get_property(whisper_upstream SOURCE_DIR)

# Where models come from: pinned revisions of Hugging Face repositories. audio2_whisper_stt
# reads them from model_sources.txt, installed below, and downloads ggml-NAME.bin from them,
# checking each file against the SHA256 and size Hugging Face reports for it at that revision.
# To update, change a revision; the hashes below of the models of that revision change with it.
set(WHISPER_MODELS_REPO "https://huggingface.co/ggerganov/whisper.cpp")
set(WHISPER_MODELS_REVISION "5359861c739e955e79d9a303bcbc70fb988958b1")
set(WHISPER_VAD_REPO "https://huggingface.co/ggml-org/whisper-vad")
set(WHISPER_VAD_REVISION "9ffd54a1e1ee413ddf265af9913beaf518d1639b")

# Hashes known without asking Hugging Face: of base.en, the usual model, and of the VAD model
set(WHISPER_BASE_EN_HASH "a03779c86df3323075f5e796cb2ce5029f00ec8869eee3fdfb897afe36c6d002")
set(WHISPER_VAD_MODEL "silero-v6.2.0")
set(WHISPER_VAD_MODEL_HASH "2aa269b785eeb53a82983a20501ddf7c1d9c48e33ab63a41391ac6c9f7fb6987")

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

# Set var to the SHA256 of model ggml-NAME.bin at the pinned revision, from Hugging Face's list
# of the revision's files (each with its lfs.oid, the SHA256, and lfs.size). The list is kept in
# the build folder: the revision is fixed, so it does not change.
function(look_up_model_hash name var)
  set(listing "${CMAKE_CURRENT_BINARY_DIR}/whisper_models_${WHISPER_MODELS_REVISION}.json")
  if(NOT EXISTS "${listing}")
    set(api "https://huggingface.co/api/models/ggerganov/whisper.cpp/tree/${WHISPER_MODELS_REVISION}")
    file(DOWNLOAD "${api}" "${listing}.part" TLS_VERIFY ON STATUS status)
    list(GET status 0 code)
    if(NOT code EQUAL 0)
      list(GET status 1 message)
      file(REMOVE "${listing}.part")
      message(FATAL_ERROR "Cannot read the list of whisper models from ${api}: ${message}")
    endif()
    file(RENAME "${listing}.part" "${listing}")
  endif()
  file(READ "${listing}" json)
  string(JSON count LENGTH "${json}")
  math(EXPR last "${count} - 1")
  foreach(i RANGE ${last})
    string(JSON path GET "${json}" ${i} path)
    if(path STREQUAL "ggml-${name}.bin")
      string(JSON hash ERROR_VARIABLE no_lfs GET "${json}" ${i} lfs oid)
      if(no_lfs OR NOT hash MATCHES "^[0-9a-f]+$")
        message(FATAL_ERROR "Hugging Face gives no SHA256 for whisper model ${name}")
      endif()
      set(${var} "${hash}" PARENT_SCOPE)
      return()
    endif()
  endforeach()
  message(FATAL_ERROR "There is no whisper model ${name} (WHISPER_VENDOR_MODEL). The models are "
    "listed at ${WHISPER_MODELS_REPO}/tree/${WHISPER_MODELS_REVISION}")
endfunction()

set(WHISPER_DEFAULT_LINE "")
if(WHISPER_VENDOR_INSTALL_MODELS)
  if(NOT WHISPER_VENDOR_MODEL MATCHES "^[A-Za-z0-9._-]+$")
    message(FATAL_ERROR "WHISPER_VENDOR_MODEL must be one model name, such as small.en")
  endif()
  if(WHISPER_VENDOR_MODEL STREQUAL "base.en")
    set(model_hash "${WHISPER_BASE_EN_HASH}")
  else()
    look_up_model_hash("${WHISPER_VENDOR_MODEL}" model_hash)
  endif()
  # Only the chosen model is installed: forget one chosen before
  file(GLOB previous "${WHISPER_MODEL_DIR}/ggml-*.bin")
  foreach(file ${previous})
    get_filename_component(name "${file}" NAME)
    if(NOT name STREQUAL "ggml-${WHISPER_VENDOR_MODEL}.bin" AND
      NOT name STREQUAL "ggml-${WHISPER_VAD_MODEL}.bin")
      file(REMOVE "${file}")
    endif()
  endforeach()
  download_model(
    "${WHISPER_MODELS_REPO}/resolve/${WHISPER_MODELS_REVISION}/ggml-${WHISPER_VENDOR_MODEL}.bin"
    "${WHISPER_MODEL_DIR}/ggml-${WHISPER_VENDOR_MODEL}.bin" "${model_hash}")
  download_model(
    "${WHISPER_VAD_REPO}/resolve/${WHISPER_VAD_REVISION}/ggml-${WHISPER_VAD_MODEL}.bin"
    "${WHISPER_MODEL_DIR}/ggml-${WHISPER_VAD_MODEL}.bin" "${WHISPER_VAD_MODEL_HASH}")
  # The engine's default model is the one installed
  set(WHISPER_DEFAULT_LINE "default ${WHISPER_VENDOR_MODEL}")
endif()
configure_file(model_sources.txt.in model_sources.txt @ONLY)

# The library, its headers, and its CMake package configuration (find_package(whisper)), less
# the pkg-config files and any programs
install(
  DIRECTORY "${WHISPER_STAGING_DIR}/"
  DESTINATION "."
  USE_SOURCE_PERMISSIONS
  PATTERN "bin" EXCLUDE
  PATTERN "pkgconfig" EXCLUDE
)
if(WIN32)
  # Windows puts the libraries (DLLs) in bin, next to any programs
  install(
    DIRECTORY "${WHISPER_STAGING_DIR}/bin/"
    DESTINATION "bin"
    FILES_MATCHING PATTERN "*.dll"
  )
endif()

if(WHISPER_VENDOR_INSTALL_MODELS)
  # The default models, so that they need not be downloaded at run time
  install(
    DIRECTORY "${WHISPER_MODEL_DIR}/"
    DESTINATION "share/${PROJECT_NAME}/models"
  )
endif()

# whisper-server, where ros2 run and launch find programs: an HTTP transcription server, used by
# the whisper_server provider of audio2_stt_node (audio2's stt_whisper_server.launch.py)
if(WIN32)
  set(WHISPER_SERVER_PROGRAM "whisper-server.exe")
else()
  set(WHISPER_SERVER_PROGRAM "whisper-server")
endif()
install(
  PROGRAMS "${WHISPER_STAGING_DIR}/bin/${WHISPER_SERVER_PROGRAM}"
  DESTINATION "lib/${PROJECT_NAME}"
)

# Where models are downloaded from, for audio2_whisper_stt
install(
  FILES "${CMAKE_CURRENT_BINARY_DIR}/model_sources.txt"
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
