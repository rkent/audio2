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

#ifndef AUDIO2_STREAM__AMENT_INDEX_HPP_
#define AUDIO2_STREAM__AMENT_INDEX_HPP_

// The ament resource index, the same on every distribution. Some releases of ament_index_cpp
// have functions that use std::filesystem::path: 1.8.4 (Jazzy) and 1.14 (Rolling, 2026), which
// removed the older ones. Others have only the older ones: 1.4 (Humble), 1.8.0 to 1.8.3 (Jazzy,
// among them 1.8.2 in Jazzy's Windows release), 1.11 (Kilted). The version number does not tell
// them apart, so the header that comes with the newer functions does.

#include <filesystem>
#include <map>
#include <optional>
#include <string>

#include "ament_index_cpp/get_resource.hpp"
#include "ament_index_cpp/get_resources.hpp"

#if __has_include("ament_index_cpp/get_package_share_path.hpp")
#define AUDIO2_STREAM_AMENT_INDEX_PATHS 1
#include "ament_index_cpp/get_package_share_path.hpp"
#else
#define AUDIO2_STREAM_AMENT_INDEX_PATHS 0
#include "ament_index_cpp/get_package_share_directory.hpp"
#endif

namespace audio2_stream::ament_index
{

// The share directory of package. Throws ament_index_cpp::PackageNotFoundError if it is not
// installed.
inline std::filesystem::path package_share_path(const std::string & package)
{
#if AUDIO2_STREAM_AMENT_INDEX_PATHS
  return ament_index_cpp::get_package_share_path(package);
#else
  return std::filesystem::path(ament_index_cpp::get_package_share_directory(package));
#endif
}

struct Resource
{
  std::string contents;
  std::filesystem::path prefix;  // Installation prefix of the package that registers it
};

// The resource of type and name, or nothing if there is none
inline std::optional<Resource> get_resource(const std::string & type, const std::string & name)
{
#if AUDIO2_STREAM_AMENT_INDEX_PATHS
  auto found = ament_index_cpp::get_resource(type, name);
  if (!found.resourcePath) {
    return std::nullopt;
  }
  return Resource{found.contents, *found.resourcePath};
#else
  std::string contents, prefix;
  if (!ament_index_cpp::get_resource(type, name, contents, &prefix)) {
    return std::nullopt;
  }
  return Resource{contents, prefix};
#endif
}

// The names of the resources of type, each with the installation prefix of its package
inline std::map<std::string, std::filesystem::path> get_resources(const std::string & type)
{
#if AUDIO2_STREAM_AMENT_INDEX_PATHS
  return ament_index_cpp::get_resources_by_name(type);
#else
  std::map<std::string, std::filesystem::path> resources;
  for (const auto & [name, prefix] : ament_index_cpp::get_resources(type)) {
    resources.emplace(name, prefix);
  }
  return resources;
#endif
}

}  // namespace audio2_stream::ament_index

#endif  // AUDIO2_STREAM__AMENT_INDEX_HPP_
