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

#ifndef SCHEMAERRORFILTER_HPP_
#define SCHEMAERRORFILTER_HPP_

// Removes ONNX's "Schema error: " lines from std::cerr. Debian and Ubuntu build ONNX Runtime
// with ONNX as a shared library (libonnx.so.1) whose operator schemas register themselves when
// first looked up, and ONNX Runtime registers the same schemas when it starts. The first model
// loaded in a process then prints about 600 "Schema error: Trying to register schema with name
// ... but it is already registered" lines, each followed by an empty line. They are harmless:
// the schemas are the same ones. The ONNX Runtime that sherpa-onnx downloads has ONNX built in
// without that registration, and prints none. Internal to audio2_sherpa_stt; not installed.

#include <mutex>
#include <streambuf>
#include <string>

namespace audio2_sherpa_stt
{

// Passes what is written to it on to another stream buffer, less lines that start with
// "Schema error: " and an empty line after one. A line is passed on as soon as it cannot be one
// of those, so that output without a line end is not held back.
class SchemaErrorFilter : public std::streambuf
{
public:
  explicit SchemaErrorFilter(std::streambuf * out);

protected:
  int_type overflow(int_type c) override;
  std::streamsize xsputn(const char * text, std::streamsize count) override;
  int sync() override;

private:
  enum class State
  {
    LINE_START,  // the start of a line: kept in start_ until it differs from the prefix
    PASS,        // passing the rest of the line on
    DROP,        // dropping the rest of a "Schema error: " line
    AFTER_DROP,  // the start of the line after one dropped: drop it if it is empty
  };

  void put(char c);

  std::streambuf * out_;
  std::mutex mutex_;
  State state_ = State::LINE_START;
  std::string start_;
};

// Filters std::cerr through a SchemaErrorFilter, from the first call on, for the rest of the
// process. Call before the first model is loaded.
void filter_schema_errors();

}  // namespace audio2_sherpa_stt

#endif  // SCHEMAERRORFILTER_HPP_
