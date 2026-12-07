# Targets for the sherpa-onnx libraries sherpa_onnx_vendor installs, which come with no CMake
# package configuration of their own:
#   sherpa_onnx::cxx_api  the C++ API (sherpa-onnx/c-api/cxx-api.h), namespace sherpa_onnx::cxx
#   sherpa_onnx::c_api    the C API (sherpa-onnx/c-api/c-api.h)

get_filename_component(_sherpa_onnx_prefix "${sherpa_onnx_vendor_DIR}/../../.." ABSOLUTE)

if(NOT TARGET sherpa_onnx::c_api)
  add_library(sherpa_onnx::c_api SHARED IMPORTED)
  set_target_properties(sherpa_onnx::c_api PROPERTIES
    IMPORTED_LOCATION "${_sherpa_onnx_prefix}/lib/${CMAKE_SHARED_LIBRARY_PREFIX}sherpa-onnx-c-api${CMAKE_SHARED_LIBRARY_SUFFIX}"
    INTERFACE_INCLUDE_DIRECTORIES "${_sherpa_onnx_prefix}/include"
  )
endif()

if(NOT TARGET sherpa_onnx::cxx_api)
  add_library(sherpa_onnx::cxx_api SHARED IMPORTED)
  set_target_properties(sherpa_onnx::cxx_api PROPERTIES
    IMPORTED_LOCATION "${_sherpa_onnx_prefix}/lib/${CMAKE_SHARED_LIBRARY_PREFIX}sherpa-onnx-cxx-api${CMAKE_SHARED_LIBRARY_SUFFIX}"
    INTERFACE_INCLUDE_DIRECTORIES "${_sherpa_onnx_prefix}/include"
    INTERFACE_LINK_LIBRARIES sherpa_onnx::c_api
  )
endif()

unset(_sherpa_onnx_prefix)
