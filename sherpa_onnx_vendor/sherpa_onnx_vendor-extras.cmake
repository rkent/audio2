# Targets for the sherpa-onnx libraries sherpa_onnx_vendor installs, which come with no CMake
# package configuration of their own:
#   sherpa_onnx::cxx_api  the C++ API (sherpa-onnx/c-api/cxx-api.h), namespace sherpa_onnx::cxx
#   sherpa_onnx::c_api    the C API (sherpa-onnx/c-api/c-api.h)

get_filename_component(_sherpa_onnx_prefix "${sherpa_onnx_vendor_DIR}/../../.." ABSOLUTE)

# Set the imported library of target for library name: on Windows the DLL in bin and its import
# library in lib, elsewhere the shared library in lib
function(_sherpa_onnx_set_location target name)
  if(WIN32)
    set_target_properties(${target} PROPERTIES
      IMPORTED_LOCATION "${_sherpa_onnx_prefix}/bin/${name}.dll"
      IMPORTED_IMPLIB "${_sherpa_onnx_prefix}/lib/${name}.lib"
    )
  else()
    set_target_properties(${target} PROPERTIES
      IMPORTED_LOCATION
      "${_sherpa_onnx_prefix}/lib/${CMAKE_SHARED_LIBRARY_PREFIX}${name}${CMAKE_SHARED_LIBRARY_SUFFIX}"
    )
  endif()
endfunction()

if(NOT TARGET sherpa_onnx::c_api)
  add_library(sherpa_onnx::c_api SHARED IMPORTED)
  _sherpa_onnx_set_location(sherpa_onnx::c_api sherpa-onnx-c-api)
  set_target_properties(sherpa_onnx::c_api PROPERTIES
    INTERFACE_INCLUDE_DIRECTORIES "${_sherpa_onnx_prefix}/include"
  )
endif()

if(NOT TARGET sherpa_onnx::cxx_api)
  add_library(sherpa_onnx::cxx_api SHARED IMPORTED)
  _sherpa_onnx_set_location(sherpa_onnx::cxx_api sherpa-onnx-cxx-api)
  set_target_properties(sherpa_onnx::cxx_api PROPERTIES
    INTERFACE_INCLUDE_DIRECTORIES "${_sherpa_onnx_prefix}/include"
    INTERFACE_LINK_LIBRARIES sherpa_onnx::c_api
  )
endif()

unset(_sherpa_onnx_prefix)
