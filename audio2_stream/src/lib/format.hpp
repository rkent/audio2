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

#ifndef LIB__FORMAT_HPP_
#define LIB__FORMAT_HPP_

// Internal to the audio2_stream library; not installed.
//
// audio2_stream::format is std::format where the standard library has it. GCC 11 (Ubuntu 22.04,
// ROS 2 Humble) does not, so there it is a small substitute that handles what this library
// uses: plain {} fields, each printed as an ostream would, and the {{ and }} escapes.

#include <version>

#ifdef __cpp_lib_format

#include <format>

namespace audio2_stream
{
using std::format;
}  // namespace audio2_stream

#else

#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>

namespace audio2_stream
{

namespace format_detail
{

// Write the text of fmt up to its next {} field to out, and consume both. Returns false if
// fmt has no more fields (all of it has then been written).
inline bool write_to_field(std::ostringstream & out, std::string_view & fmt)
{
  while (!fmt.empty()) {
    const char c = fmt.front();
    if ((c == '{' || c == '}') && fmt.size() > 1 && fmt[1] == c) {
      out << c;
      fmt.remove_prefix(2);
    } else if (c == '{') {
      if (fmt.size() < 2 || fmt[1] != '}') {
        throw std::invalid_argument("audio2_stream::format supports only {} fields");
      }
      fmt.remove_prefix(2);
      return true;
    } else {
      out << c;
      fmt.remove_prefix(1);
    }
  }
  return false;
}

}  // namespace format_detail

template<typename ... Args>
std::string format(std::string_view fmt, const Args &... args)
{
  std::ostringstream out;
  auto write_arg = [&](const auto & arg) {
      if (!format_detail::write_to_field(out, fmt)) {
        throw std::invalid_argument("audio2_stream::format given more arguments than fields");
      }
      out << arg;
    };
  (write_arg(args), ...);
  if (format_detail::write_to_field(out, fmt)) {
    throw std::invalid_argument("audio2_stream::format given fewer arguments than fields");
  }
  return out.str();
}

}  // namespace audio2_stream

#endif  // __cpp_lib_format

#endif  // LIB__FORMAT_HPP_
