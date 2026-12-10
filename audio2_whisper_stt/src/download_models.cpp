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

// Download whisper.cpp models into the folder the engine looks in, ahead of time, so that a
// robot need not download them when it first transcribes:
//
//   ros2 run audio2_whisper_stt download_models [--cache-dir DIR] [NAME ...]
//
// With no NAME, the models the engine uses by default: base.en (or the model whisper_cpp_vendor
// installed) and the Silero voice activity detector. Models that are installed or already
// downloaded are left alone.

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "ModelStore.hpp"

using audio2_whisper_stt::DEFAULT_CACHE_DIR;
using audio2_whisper_stt::DEFAULT_VAD_MODEL;

namespace
{

void usage(std::FILE * out)
{
  std::fprintf(out,
    "Usage: download_models [--cache-dir DIR] [NAME ...]\n"
    "Download whisper.cpp models, such as small.en or large-v3-turbo, for audio2_whisper_stt.\n"
    "With no NAME, the default models: %s and %s.\n"
    "  --cache-dir DIR  folder to download into, as the whisper.cache_dir parameter of the\n"
    "                   node (default: %s, in the working directory)\n",
    audio2_whisper_stt::default_model().c_str(), DEFAULT_VAD_MODEL, DEFAULT_CACHE_DIR);
}

}  // namespace

int main(int argc, char ** argv)
{
  audio2_whisper_stt::ModelSearch search;
  search.cache_dir = DEFAULT_CACHE_DIR;
  search.download = true;
  std::vector<std::string> names;
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--help") == 0 || std::strcmp(argv[i], "-h") == 0) {
      usage(stdout);
      return 0;
    } else if (std::strcmp(argv[i], "--cache-dir") == 0 && i + 1 < argc) {
      search.cache_dir = argv[++i];
    } else if (argv[i][0] == '-') {
      usage(stderr);
      return 2;
    } else {
      names.push_back(argv[i]);
    }
  }
  if (names.empty()) {
    names = {audio2_whisper_stt::default_model(), DEFAULT_VAD_MODEL};
  }

  int failures = 0;
  for (const auto & name : names) {
    std::string error;
    auto path = audio2_whisper_stt::find_model(name, search, error);
    if (path) {
      std::printf("%s: %s\n", name.c_str(), path->c_str());
    } else {
      std::fprintf(stderr, "%s: %s\n", name.c_str(), error.c_str());
      ++failures;
    }
  }
  return failures == 0 ? 0 : 1;
}
