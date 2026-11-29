#ifndef AUDIO2_STREAM_FORMAT_HPP
#define AUDIO2_STREAM_FORMAT_HPP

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

#endif  // AUDIO2_STREAM_FORMAT_HPP
