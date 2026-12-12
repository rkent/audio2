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

#include "SchemaErrorFilter.hpp"

#include <iostream>
#include <string_view>

namespace audio2_sherpa_stt
{

namespace
{
constexpr std::string_view PREFIX = "Schema error: ";
}  // namespace

SchemaErrorFilter::SchemaErrorFilter(std::streambuf * out)
: out_(out)
{
}

SchemaErrorFilter::int_type SchemaErrorFilter::overflow(int_type c)
{
  if (traits_type::eq_int_type(c, traits_type::eof())) {
    return traits_type::not_eof(c);
  }
  std::lock_guard<std::mutex> lock(mutex_);
  put(traits_type::to_char_type(c));
  return c;
}

std::streamsize SchemaErrorFilter::xsputn(const char * text, std::streamsize count)
{
  std::lock_guard<std::mutex> lock(mutex_);
  for (std::streamsize i = 0; i < count; ++i) {
    put(text[i]);
  }
  return count;
}

int SchemaErrorFilter::sync()
{
  // The start of a line that may yet be "Schema error: " stays until it is known
  return out_->pubsync();
}

void SchemaErrorFilter::put(char c)
{
  if (state_ == State::AFTER_DROP) {
    state_ = State::LINE_START;
    if (c == '\n') {
      return;
    }
  }
  switch (state_) {
    case State::LINE_START:
      start_ += c;
      if (start_ == PREFIX) {
        start_.clear();
        state_ = State::DROP;
      } else if (PREFIX.compare(0, start_.size(), start_) != 0) {
        out_->sputn(start_.data(), static_cast<std::streamsize>(start_.size()));
        state_ = c == '\n' ? State::LINE_START : State::PASS;
        start_.clear();
      }
      break;
    case State::PASS:
      out_->sputc(c);
      if (c == '\n') {
        state_ = State::LINE_START;
      }
      break;
    case State::DROP:
      if (c == '\n') {
        state_ = State::AFTER_DROP;
      }
      break;
    case State::AFTER_DROP:
      break;
  }
}

void filter_schema_errors()
{
  static std::once_flag once;
  std::call_once(once, []() {
      // Never deleted: std::cerr may be written to while static objects are destroyed
      std::cerr.rdbuf(new SchemaErrorFilter(std::cerr.rdbuf()));
    });
}

}  // namespace audio2_sherpa_stt
