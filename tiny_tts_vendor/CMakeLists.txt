cmake_minimum_required(VERSION 3.20)
project(tiny_tts_vendor NONE)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

# Where Python packages go in the install space, e.g. lib/python3.12/site-packages
ament_get_python_install_dir(PYTHON_INSTALL_DIR)

include(ExternalProject)

# Upstream TinyTTS, pinned to a known-good commit
set(TINY_TTS_GIT_URL "https://github.com/tronghieuit/tiny-tts.git")
set(TINY_TTS_GIT_TAG "bf74caa13889a2f45ce3fc4e3c54a0fe4cba1bfc")

set(TINY_TTS_STAGING_DIR "${CMAKE_CURRENT_BINARY_DIR}/staging")

# Upstream is a pure Python project, so ament_vendor() (which builds with CMake) does not
# apply. Fetch the pinned commit and install it with pip into a staging directory; the
# install() rules below copy it into the install space.
# --no-deps: the runtime dependencies are installed separately (see package.xml), so pip
#   must not pull them, or their own dependencies, in here.
# --no-build-isolation: build with the system setuptools rather than downloading one.
externalproject_add(tiny_tts_upstream
  GIT_REPOSITORY "${TINY_TTS_GIT_URL}"
  GIT_TAG "${TINY_TTS_GIT_TAG}"
  # Do not contact the remote again once the pinned commit has been fetched
  UPDATE_DISCONNECTED TRUE
  CONFIGURE_COMMAND ""
  BUILD_COMMAND
    ${CMAKE_COMMAND} -E rm -rf "${TINY_TTS_STAGING_DIR}"
    COMMAND
    ${Python3_EXECUTABLE} -m pip install
      --no-deps --no-build-isolation --no-compile
      --disable-pip-version-check --no-warn-script-location
      --target "${TINY_TTS_STAGING_DIR}"
      <SOURCE_DIR>
  INSTALL_COMMAND ""
)
externalproject_get_property(tiny_tts_upstream SOURCE_DIR)

# The tiny_tts package and its metadata. pip's bin/ (the tiny-tts command line script) is
# left out.
install(
  DIRECTORY "${TINY_TTS_STAGING_DIR}/"
  DESTINATION "${PYTHON_INSTALL_DIR}"
  PATTERN "bin" EXCLUDE
)

# The model checkpoint, so that it need not be downloaded from Hugging Face at run time
install(
  FILES "${SOURCE_DIR}/checkpoints/G.pth"
  DESTINATION "share/${PROJECT_NAME}/checkpoints"
)

install(
  FILES "${SOURCE_DIR}/LICENSE"
  DESTINATION "share/${PROJECT_NAME}"
  RENAME "LICENSE.tiny-tts"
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
