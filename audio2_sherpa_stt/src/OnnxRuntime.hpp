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

#ifndef ONNXRUNTIME_HPP_
#define ONNXRUNTIME_HPP_

// What the engines do before they use sherpa-onnx and its ONNX Runtime. Internal to
// audio2_sherpa_stt.

#include <optional>
#include <string>

namespace audio2_sherpa_stt
{

// Call before the first call into sherpa-onnx; an error message if ONNX Runtime cannot be
// used. On Windows, loads sherpa_onnx_vendor's ONNX Runtime by its path. Everywhere, removes
// ONNX's harmless "Schema error" lines from std::cerr (SchemaErrorFilter.hpp).
std::optional<std::string> prepare_onnxruntime();

// The provider string for sherpa-onnx: the provider with this package's ONNX Runtime options
// (config/onnxruntime.config: threads that wait sleep rather than spin), unless it names a
// configuration of its own ("cuda:FILE")
std::string provider_with_options(const std::string & provider);

}  // namespace audio2_sherpa_stt

#endif  // ONNXRUNTIME_HPP_
