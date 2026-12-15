cmake_minimum_required(VERSION 3.20)
project(tiny_voca_vendor NONE)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

# Where Python packages go in the install space, e.g. lib/python3.12/site-packages
ament_get_python_install_dir(PYTHON_INSTALL_DIR)

include(ExternalProject)

# dizione, tiny-voca's phonemizer (English text to phoneme ids; NumPy only), pinned to a
# known-good commit. Its data files are not in the repository: they come with the model below.
set(DIZIONE_GIT_URL "https://github.com/n4ze3m/dizione.git")
set(DIZIONE_GIT_TAG "8cd889e4de7be6bd1dd2e6891344a0729fa14dd4")

set(DIZIONE_STAGING_DIR "${CMAKE_CURRENT_BINARY_DIR}/staging")

# Upstream is a pure Python project, so ament_vendor() (which builds with CMake) does not
# apply. Fetch the pinned commit and copy its package (src/dizione, with its data) into a
# staging directory; the install() rules below copy that into the install space. It is copied
# rather than installed with pip, as the setuptools of older distributions (59, on Ubuntu
# 22.04) cannot read its pyproject.toml and install an empty package. Its one dependency,
# NumPy, is installed separately (see package.xml).
externalproject_add(dizione_upstream
  GIT_REPOSITORY "${DIZIONE_GIT_URL}"
  GIT_TAG "${DIZIONE_GIT_TAG}"
  # Do not contact the remote again once the pinned commit has been fetched
  UPDATE_DISCONNECTED TRUE
  # git's progress messages ("Cloning into ...", "HEAD is now at ...") go to logs in the
  # build directory rather than colcon's stderr; a failing step still prints its log
  LOG_DOWNLOAD TRUE
  LOG_UPDATE TRUE
  LOG_OUTPUT_ON_FAILURE TRUE
  CONFIGURE_COMMAND ""
  BUILD_COMMAND
    ${CMAKE_COMMAND} -E rm -rf "${DIZIONE_STAGING_DIR}"
    COMMAND
    ${CMAKE_COMMAND} -E copy_directory <SOURCE_DIR>/src/dizione "${DIZIONE_STAGING_DIR}/dizione"
  INSTALL_COMMAND ""
)
externalproject_get_property(dizione_upstream SOURCE_DIR)

# The model files, from Hugging Face at a pinned revision, laid out as in the repository (as
# "hf download n4ze3m/tiny-voca" gives them), less the PyTorch and GGUF weights and the samples.
set(TINY_VOCA_REVISION "5fe06641d0afecb3c04bc9faca2cf64d9b2b1600")
set(TINY_VOCA_URL "https://huggingface.co/n4ze3m/tiny-voca/resolve/${TINY_VOCA_REVISION}")
set(TINY_VOCA_DIR "${CMAKE_CURRENT_BINARY_DIR}/model")
# Pairs of file and SHA256
set(TINY_VOCA_FILES
  LICENSE cfc7749b96f63bd31c3c42b5c471bf756814053e847c10f3eb003417bc523d30
  config.json 27bcbf322fc428581f0e959be1c141dd7751c61f4fed5eded326e779b215f69c
  onnx/model.onnx fe6d918791a15b82e37465981d7f27a070e46b46635e5a3482fc8dff87a1ae46
  phonemizer/LICENSE.cmudict bd4ce8e44170a5f9f481310ca85c51de3c4f851a65e679b40e603b143bd3542a
  phonemizer/LICENSE.homograph-data cfc7749b96f63bd31c3c42b5c471bf756814053e847c10f3eb003417bc523d30
  phonemizer/align.json 864763dbd558a864950266b2c30627f1cad203e75062ee842ee63c653e823b75
  phonemizer/g2p.json c518fd839ea0109c0b2b4f778c17506bf0d7653557b8b8c97a4c8dd9883d4432
  phonemizer/g2p.npz eb3fd519ff00e72d850928d2fccb968adc36134bca2f3bda09de7e794c2ed01b
  phonemizer/homographs.json 9c3a96fcdf79fa27d1b3686dc6a507c37e4f754966928608ee9ddb617ba39192
  phonemizer/lexicon.json 4d67c1f94b86405a5b8766fb13b8cd92a1371204767dd709582a337e8e0ab334
  phonemizer/lexicon.tsv 3fc930345c6b3cabc533981c4b212fa309eec83913fcdbd42919338270d64b06
  phonemizer/sources.json f4c54924d30a5bc0bc1e3d7b058adb924484b3fab8541bc8d8bcecfb028fdbad
)
# Download each file unless it is already there, with the right hash
list(LENGTH TINY_VOCA_FILES _count)
math(EXPR _last "${_count} - 1")
foreach(_index RANGE 0 ${_last} 2)
  math(EXPR _hash_index "${_index} + 1")
  list(GET TINY_VOCA_FILES ${_index} _file)
  list(GET TINY_VOCA_FILES ${_hash_index} _expected)
  set(_path "${TINY_VOCA_DIR}/${_file}")
  set(_hash "")
  if(EXISTS "${_path}")
    file(SHA256 "${_path}" _hash)
  endif()
  if(NOT _hash STREQUAL _expected)
    message(STATUS "Downloading tiny-voca ${_file}")
    file(DOWNLOAD "${TINY_VOCA_URL}/${_file}" "${_path}"
      EXPECTED_HASH "SHA256=${_expected}"
      TLS_VERIFY ON
      STATUS _download_status)
    list(GET _download_status 0 _download_code)
    if(NOT _download_code EQUAL 0)
      list(GET _download_status 1 _download_message)
      message(FATAL_ERROR "Cannot download tiny-voca ${_file}: ${_download_message}")
    endif()
  endif()
endforeach()

# The dizione package
install(
  DIRECTORY "${DIZIONE_STAGING_DIR}/"
  DESTINATION "${PYTHON_INSTALL_DIR}"
  PATTERN "__pycache__" EXCLUDE
)

# The model, so that it need not be downloaded at run time
install(
  DIRECTORY "${TINY_VOCA_DIR}/"
  DESTINATION "share/${PROJECT_NAME}/model"
)

install(
  FILES "${SOURCE_DIR}/LICENSE"
  DESTINATION "share/${PROJECT_NAME}"
  RENAME "LICENSE.dizione"
)

# Add the install space's PYTHON_INSTALL_DIR to PYTHONPATH, as ament_cmake_python does for
# packages it installs
set(AMENT_CMAKE_ENVIRONMENT_HOOKS_DESC_pythonpath
  "prepend-non-duplicate;PYTHONPATH;${PYTHON_INSTALL_DIR}")
ament_environment_hooks("${ament_cmake_package_templates_ENVIRONMENT_HOOK_PYTHONPATH}")

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # This package has no source files of its own to check for copyright notices
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
