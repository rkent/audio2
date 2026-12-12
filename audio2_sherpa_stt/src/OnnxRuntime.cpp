// Copyright (c) 2026 R. Kent James <kent@caspia.com>
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "OnnxRuntime.hpp"

#include <filesystem>

#include "ament_index_cpp/get_package_prefix.hpp"
#include "audio2_stream/ament_index.hpp"
#include "rclcpp/rclcpp.hpp"
#include "SchemaErrorFilter.hpp"

#ifdef _WIN32
#include <windows.h>
#endif

namespace audio2_sherpa_stt
{

namespace
{

// On Windows, load sherpa_onnx_vendor's ONNX Runtime, by its path, before sherpa-onnx is first
// used; an error message if it cannot be. sherpa-onnx-c-api.dll asks for onnxruntime.dll by
// name, and Windows looks in System32 before PATH, where Windows ships an old ONNX Runtime of
// its own that sherpa-onnx cannot use (it fails to load, with error 193). A DLL already loaded
// is used in place of searching, so this one is, once loaded. For that to come first,
// sherpa-onnx's DLLs are delay-loaded (CMakeLists.txt): they load at the first call into them.
std::optional<std::string> load_onnxruntime()
{
#ifdef _WIN32
  static const std::optional<std::string> error = []() -> std::optional<std::string> {
      std::filesystem::path path;
      try {
        path = std::filesystem::path(ament_index_cpp::get_package_prefix("sherpa_onnx_vendor")) /
          "bin" / "onnxruntime.dll";
      } catch (const std::exception & e) {
        return std::string("cannot find sherpa_onnx_vendor's ONNX Runtime: ") + e.what();
      }
      // Another onnxruntime.dll already loaded would be the one sherpa-onnx gets
      if (HMODULE loaded = GetModuleHandleW(L"onnxruntime.dll")) {
        wchar_t name[MAX_PATH];
        const DWORD length = GetModuleFileNameW(loaded, name, MAX_PATH);
        std::error_code ec;
        if (length == 0 || !std::filesystem::equivalent(std::filesystem::path(name), path, ec)) {
          return "another ONNX Runtime, " + std::filesystem::path(name).string() +
                 ", is already loaded in this process, in place of sherpa_onnx_vendor's " +
                 path.string();
        }
        return std::nullopt;
      }
      // Its own dependencies are looked for in its folder first
      if (!LoadLibraryExW(path.c_str(), nullptr, LOAD_WITH_ALTERED_SEARCH_PATH)) {
        return "cannot load sherpa_onnx_vendor's ONNX Runtime " + path.string() +
               ": Windows error " + std::to_string(GetLastError());
      }
      return std::nullopt;
    }();
  return error;
#else
  return std::nullopt;
#endif
}

}  // namespace

std::optional<std::string> prepare_onnxruntime()
{
  if (auto problem = load_onnxruntime()) {
    return problem;
  }
  // Before the first model loads, which is when Debian's ONNX Runtime prints them
  filter_schema_errors();
  return std::nullopt;
}

std::string provider_with_options(const std::string & provider)
{
  if (provider.find(':') != std::string::npos) {
    return provider;
  }
  static const std::string options = [] {
      try {
        const auto path = audio2_stream::ament_index::package_share_path("audio2_sherpa_stt") /
          "config" / "onnxruntime.config";
        if (std::filesystem::is_regular_file(path)) {
          return path.string();
        }
      } catch (const std::exception &) {
      }
      RCLCPP_WARN(rclcpp::get_logger("audio2_sherpa_stt"),
      "Cannot find audio2_sherpa_stt's config/onnxruntime.config: ONNX Runtime's threads will "
      "busy-wait, using more CPU");
      return std::string();
    }();
  return options.empty() ? provider : provider + ":" + options;
}

}  // namespace audio2_sherpa_stt
