cmake_minimum_required(VERSION 3.20)
project(ixwebsocket_vendor NONE)

find_package(ament_cmake REQUIRED)

include(ExternalProject)

# IXWebSocket, pinned to a release
set(IXWEBSOCKET_GIT_URL "https://github.com/machinezone/IXWebSocket.git")
set(IXWEBSOCKET_GIT_TAG "3d9c87b546f2eb9ac42f4f5d213ea0f191181fe7")  # v13.0.0

set(IXWEBSOCKET_STAGING_DIR "${CMAKE_CURRENT_BINARY_DIR}/staging")

# Upstream builds with CMake. It is built and installed into a staging directory; the install()
# rules below copy that into the install space. ament_vendor() would do the same, but is not
# available on every distribution this repository supports.
#
# It is built as a static library, compiled as position-independent code so that it can be
# linked into a plugin's shared library, which then needs no IXWebSocket library at run time.
# Without TLS (ws:// only) and without zlib (no permessage-deflate compression), so that it
# needs no other library.
externalproject_add(ixwebsocket_upstream
  GIT_REPOSITORY "${IXWEBSOCKET_GIT_URL}"
  GIT_TAG "${IXWEBSOCKET_GIT_TAG}"
  GIT_SHALLOW FALSE
  # Do not contact the remote again once the pinned commit has been fetched
  UPDATE_DISCONNECTED TRUE
  # git's progress messages go to logs in the build directory rather than colcon's stderr; a
  # failing step still prints its log
  LOG_DOWNLOAD TRUE
  LOG_UPDATE TRUE
  LOG_OUTPUT_ON_FAILURE TRUE
  CMAKE_ARGS
    -DCMAKE_BUILD_TYPE=Release
    -DCMAKE_INSTALL_PREFIX=${IXWEBSOCKET_STAGING_DIR}
    -DCMAKE_INSTALL_LIBDIR=lib
    -DCMAKE_POSITION_INDEPENDENT_CODE=ON
    -DBUILD_SHARED_LIBS=OFF
    -DUSE_TLS=OFF
    -DUSE_ZLIB=OFF
    -DUSE_WS=OFF
    -DUSE_TEST=OFF
)
externalproject_get_property(ixwebsocket_upstream SOURCE_DIR)

# The library, its headers, and its CMake package configuration (find_package(ixwebsocket),
# target ixwebsocket::ixwebsocket), less the pkg-config file
install(
  DIRECTORY "${IXWEBSOCKET_STAGING_DIR}/"
  DESTINATION "."
  USE_SOURCE_PERMISSIONS
  PATTERN "pkgconfig" EXCLUDE
)

install(
  FILES "${SOURCE_DIR}/LICENSE.txt"
  DESTINATION "share/${PROJECT_NAME}"
  RENAME "LICENSE.IXWebSocket"
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # This package has no source files of its own to check for copyright notices
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
