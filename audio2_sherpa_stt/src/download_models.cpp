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

// Download sherpa-onnx models into the folder the engine looks in, ahead of time, so that a
// robot need not download them when it first transcribes:
//
//   ros2 run audio2_sherpa_stt download_models [--cache-dir DIR] [--models-file FILE] [NAME ...]
//
// With no NAME, the models the speech recognition engine uses by default: moonshine-tiny-en (or
// the first speech recognition model sherpa_onnx_vendor installed) and the Silero voice
// activity detector. Name pocket-tts-en for the speech synthesis engine's model and voices.
// Files that are installed or already downloaded are left alone. --list lists the models of the
// catalog.

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "ModelCatalog.hpp"

using audio2_sherpa_stt::DEFAULT_CACHE_DIR;
using audio2_sherpa_stt::DEFAULT_VAD_MODEL;
using audio2_sherpa_stt::ModelCatalog;

namespace
{

void usage(std::FILE * out)
{
  std::fprintf(out,
    "Usage: download_models [--cache-dir DIR] [--models-file FILE] [--list] [NAME ...]\n"
    "Download sherpa-onnx models, such as zipformer-en, parakeet-tdt-v2-en or pocket-tts-en\n"
    "(speech synthesis), for audio2_sherpa_stt. With no NAME, the default speech recognition\n"
    "models: %s and %s.\n"
    "  --cache-dir DIR      folder to download into, as the sherpa.cache_dir parameter of\n"
    "                       the node (default: %s, in the working directory)\n"
    "  --models-file FILE   a catalog of your own, as the sherpa.models_file parameter\n"
    "  --list               list the models, and download nothing\n",
    audio2_sherpa_stt::default_model().c_str(), DEFAULT_VAD_MODEL, DEFAULT_CACHE_DIR);
}

}  // namespace

int main(int argc, char ** argv)
{
  audio2_sherpa_stt::ModelSearch search;
  search.cache_dir = DEFAULT_CACHE_DIR;
  search.download = true;
  std::string models_file;
  bool list = false;
  std::vector<std::string> names;
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--help") == 0 || std::strcmp(argv[i], "-h") == 0) {
      usage(stdout);
      return 0;
    } else if (std::strcmp(argv[i], "--cache-dir") == 0 && i + 1 < argc) {
      search.cache_dir = argv[++i];
    } else if (std::strcmp(argv[i], "--models-file") == 0 && i + 1 < argc) {
      models_file = argv[++i];
    } else if (std::strcmp(argv[i], "--list") == 0) {
      list = true;
    } else if (argv[i][0] == '-') {
      usage(stderr);
      return 2;
    } else {
      names.push_back(argv[i]);
    }
  }

  std::string error;
  auto catalog = ModelCatalog::installed(error);
  if (catalog && !models_file.empty()) {
    auto own = ModelCatalog::read(models_file, error);
    if (own) {
      catalog->merge(*own);
    } else {
      catalog.reset();
    }
  }
  if (!catalog) {
    std::fprintf(stderr, "%s\n", error.c_str());
    return 1;
  }

  if (list) {
    for (const auto & model : catalog->models) {
      std::printf("%-22s %-24s %5.0f MB  %s\n", model.name.c_str(), model.kind.c_str(),
        static_cast<double>(model.size()) / 1e6, model.about.c_str());
    }
    return 0;
  }

  if (names.empty()) {
    names = {audio2_sherpa_stt::default_model(), DEFAULT_VAD_MODEL};
  }
  int failures = 0;
  for (const auto & name : names) {
    const auto * model = catalog->find(name);
    if (!model) {
      std::fprintf(stderr, "%s: there is no such model. The models are %s, %s\n", name.c_str(),
        catalog->names().c_str(), catalog->names(true).c_str());
      ++failures;
      continue;
    }
    auto paths = audio2_sherpa_stt::find_model(*model, search, error);
    if (!paths) {
      std::fprintf(stderr, "%s: %s\n", name.c_str(), error.c_str());
      ++failures;
      continue;
    }
    std::printf("%s:\n", name.c_str());
    for (const auto & [role, path] : *paths) {
      std::printf("  %s: %s\n", role.c_str(), path.c_str());
    }
  }
  return failures == 0 ? 0 : 1;
}
