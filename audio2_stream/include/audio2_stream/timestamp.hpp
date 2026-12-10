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

#ifndef AUDIO2_STREAM__TIMESTAMP_HPP_
#define AUDIO2_STREAM__TIMESTAMP_HPP_

#include <chrono>
#include <cstdio>
#include <string>

// utility function to format timestamps for debugging
inline std::string format_timestamp()
{
  auto time_point = std::chrono::steady_clock::now();
  auto time_since_epoch = time_point.time_since_epoch();
  auto hours = std::chrono::duration_cast<std::chrono::hours>(time_since_epoch) % 24;
  auto minutes = std::chrono::duration_cast<std::chrono::minutes>(time_since_epoch) % 60;
  auto seconds = std::chrono::duration_cast<std::chrono::seconds>(time_since_epoch) % 60;
  auto milliseconds = std::chrono::duration_cast<std::chrono::milliseconds>(time_since_epoch) %
    1000;

  char buffer[256];
  snprintf(buffer, sizeof(buffer), "%02lld:%02lld:%02lld:%03lld",
                static_cast<long long>(hours.count()), static_cast<long long>(minutes.count()),
                static_cast<long long>(seconds.count()),
                static_cast<long long>(milliseconds.count()));
  return std::string(buffer);
}

#endif  // AUDIO2_STREAM__TIMESTAMP_HPP_
