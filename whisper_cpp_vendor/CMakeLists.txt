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
  "Download the default models (base.en and Silero VAD) at build time, and install them" OFF)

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

# Where models come from: pinned revisions of Hugging Face repositories. audio2_whisper_stt
# reads them from model_sources.txt, installed below, and downloads ggml-NAME.bin from them,
# checking each file against the SHA256 and size Hugging Face reports for it at that revision.
# To update, change a revision; the hashes of the default models below must change with it.
set(WHISPER_MODELS_REPO "https://huggingface.co/ggerganov/whisper.cpp")
set(WHISPER_MODELS_REVISION "5359861c739e955e79d9a303bcbc70fb988958b1")
set(WHISPER_VAD_REPO "https://huggingface.co/ggml-org/whisper-vad")
set(WHISPER_VAD_REVISION "9ffd54a1e1ee413ddf265af9913beaf518d1639b")
configure_file(model_sources.txt.in model_sources.txt @ONLY)

# The default models, installed with WHISPER_VENDOR_INSTALL_MODELS
set(WHISPER_DEFAULT_MODEL "base.en")
set(WHISPER_DEFAULT_MODEL_HASH "a03779c86df3323075f5e796cb2ce5029f00ec8869eee3fdfb897afe36c6d002")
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

if(WHISPER_VENDOR_INSTALL_MODELS)
  download_model(
    "${WHISPER_MODELS_REPO}/resolve/${WHISPER_MODELS_REVISION}/ggml-${WHISPER_DEFAULT_MODEL}.bin"
    "${WHISPER_MODEL_DIR}/ggml-${WHISPER_DEFAULT_MODEL}.bin" "${WHISPER_DEFAULT_MODEL_HASH}")
  download_model(
    "${WHISPER_VAD_REPO}/resolve/${WHISPER_VAD_REVISION}/ggml-${WHISPER_VAD_MODEL}.bin"
    "${WHISPER_MODEL_DIR}/ggml-${WHISPER_VAD_MODEL}.bin" "${WHISPER_VAD_MODEL_HASH}")
endif()

# The library, its headers, and its CMake package configuration (find_package(whisper)), less
# the pkg-config files and any programs
install(
  DIRECTORY "${WHISPER_STAGING_DIR}/"
  DESTINATION "."
  USE_SOURCE_PERMISSIONS
  PATTERN "bin" EXCLUDE
  PATTERN "pkgconfig" EXCLUDE
)

if(WHISPER_VENDOR_INSTALL_MODELS)
  # The default models, so that they need not be downloaded at run time
  install(
    DIRECTORY "${WHISPER_MODEL_DIR}/"
    DESTINATION "share/${PROJECT_NAME}/models"
  )
endif()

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
