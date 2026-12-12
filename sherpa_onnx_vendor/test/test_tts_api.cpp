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

// The sherpa-onnx libraries this package builds include text-to-speech: this links to its C++
// API, which a build without it lacks, and calls it.

#include <gtest/gtest.h>

#include "sherpa-onnx/c-api/cxx-api.h"

namespace sherpa = sherpa_onnx::cxx;

TEST(SherpaOnnxVendor, TextToSpeechIsBuilt)
{
  // No model: refused, with sherpa-onnx's reason on standard error, rather than a crash
  sherpa::OfflineTtsConfig config;
  auto tts = sherpa::OfflineTts::Create(config);
  EXPECT_EQ(tts.Get(), nullptr);
}
