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
# Models to download and install, as whisper.cpp names them (ggml-NAME.bin). Each needs its
# hash in WHISPER_MODEL_HASHES below.
set(WHISPER_VENDOR_MODELS "base.en" CACHE STRING
  "Whisper models to install, separated by semicolons: tiny.en, base.en, small.en, tiny, base, small")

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

# Models, from Hugging Face at pinned revisions. Pairs of name and SHA256.
set(WHISPER_MODEL_REVISION "5359861c739e955e79d9a303bcbc70fb988958b1")
set(WHISPER_MODEL_URL
  "https://huggingface.co/ggerganov/whisper.cpp/resolve/${WHISPER_MODEL_REVISION}")
set(WHISPER_MODEL_HASHES
  tiny.en 921e4cf8686fdd993dcd081a5da5b6c365bfde1162e72b08d75ac75289920b1f
  base.en a03779c86df3323075f5e796cb2ce5029f00ec8869eee3fdfb897afe36c6d002
  small.en c6138d6d58ecc8322097e0f987c32f1be8bb0a18532a3f88f734d1bbf9c41e5d
  tiny be07e048e1e599ad46341c8d2a135645097a538221678b7acdd1b1919c6e1b21
  base 60ed5bc3dd14eea856493d334349b405782ddcaf0028d4b5df4088345fba2efe
  small 1be3a9b2063867b937e64e2ec7483364a79917e157fa98c5d94b5c1fffea987b
)
# The voice activity detection model, which audio2_whisper_stt always needs
set(WHISPER_VAD_MODEL "silero-v6.2.0")
set(WHISPER_VAD_REVISION "9ffd54a1e1ee413ddf265af9913beaf518d1639b")
set(WHISPER_VAD_URL "https://huggingface.co/ggml-org/whisper-vad/resolve/${WHISPER_VAD_REVISION}")
set(WHISPER_VAD_HASH "2aa269b785eeb53a82983a20501ddf7c1d9c48e33ab63a41391ac6c9f7fb6987")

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

foreach(model ${WHISPER_VENDOR_MODELS})
  list(FIND WHISPER_MODEL_HASHES "${model}" index)
  if(index EQUAL -1)
    message(FATAL_ERROR "Unknown whisper model ${model} in WHISPER_VENDOR_MODELS")
  endif()
  math(EXPR hash_index "${index} + 1")
  list(GET WHISPER_MODEL_HASHES ${hash_index} hash)
  download_model("${WHISPER_MODEL_URL}/ggml-${model}.bin" "${WHISPER_MODEL_DIR}/ggml-${model}.bin"
    "${hash}")
endforeach()
download_model("${WHISPER_VAD_URL}/ggml-${WHISPER_VAD_MODEL}.bin"
  "${WHISPER_MODEL_DIR}/ggml-${WHISPER_VAD_MODEL}.bin" "${WHISPER_VAD_HASH}")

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
