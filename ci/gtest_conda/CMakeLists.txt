# Stands in for gtest_vendor's sources (see colcon_defaults.yaml): ament_cmake_gtest
# add_subdirectory()s this and links the gtest and gtest_main targets, which here wrap the
# conda-forge gtest that RoboStack's packages are built against.
find_package(GTest CONFIG REQUIRED)
set(_empty_source "${CMAKE_CURRENT_BINARY_DIR}/empty.cpp")
file(WRITE "${_empty_source}" "")
add_library(gtest STATIC "${_empty_source}")
target_link_libraries(gtest PUBLIC GTest::gtest)
add_library(gtest_main STATIC "${_empty_source}")
target_link_libraries(gtest_main PUBLIC GTest::gtest_main)
