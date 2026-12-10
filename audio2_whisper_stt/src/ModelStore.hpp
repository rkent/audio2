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

#ifndef MODELSTORE_HPP_
#define MODELSTORE_HPP_

// Finding whisper.cpp models, and downloading them. Internal to audio2_whisper_stt.

#include <cstdint>
#include <functional>
#include <optional>
#include <string>

namespace audio2_whisper_stt
{

// The models the engine uses unless told otherwise. whisper_cpp_vendor may install another
// Whisper model, which is then the default (see default_model()).
constexpr const char * DEFAULT_MODEL = "base.en";
constexpr const char * DEFAULT_VAD_MODEL = "silero-v6.2.0";
// Folder of downloaded models, relative to the working directory, as for the piper voices
constexpr const char * DEFAULT_CACHE_DIR = ".cache/whisper_cpp";

// Where models are downloaded from, as in whisper_cpp_vendor's model_sources.txt: lines of
// "models URL", "vad URL", "list URL" and, if whisper_cpp_vendor installed a model,
// "default NAME". Blank lines and lines starting with # are ignored.
struct ModelSources
{
  // Folder URL of the Whisper models, and of the Silero voice activity detectors (silero-*)
  std::string models;
  std::string vad;
  // Web page that lists the models
  std::string list;
  // The Whisper model whisper_cpp_vendor installed, if any
  std::string default_model;

  // Parse the text of a file; nullopt, with the reason in error, if it is malformed
  static std::optional<ModelSources> parse(const std::string & text, std::string & error);
  // The sources whisper_cpp_vendor installs
  static std::optional<ModelSources> installed(std::string & error);

  // The URL of a model's file, ggml-NAME.bin
  std::string url_of(const std::string & name) const;
};

// The Whisper model to use when none is named: the one whisper_cpp_vendor installed, if it
// installed one, else DEFAULT_MODEL
std::string default_model();

// A model to download: the file ggml-NAME.bin at url, which must have this SHA256 and size
struct ModelEntry
{
  std::string name;
  std::string url;
  std::string sha256;
  std::uint64_t size = 0;
};

// Ask the server for a model's SHA256 and size. Hugging Face reports them, for a file at a
// revision, in the X-Linked-Etag and X-Linked-Size headers of the reply to a HEAD request. Returns
// nullopt, with the reason in error, if there is no such model or the server does not say.
std::optional<ModelEntry> look_up_model(
  const std::string & name, const ModelSources & sources, std::string & error);

// Called while downloading, with the bytes received so far; returns true to stop
using DownloadAbort = std::function<bool (std::uint64_t received)>;

// Download a model into directory (created if need be), as ggml-NAME.bin. It is written to a
// temporary file, and renamed only once its size and SHA256 are right. Returns the file, or
// nullopt with the reason in error.
std::optional<std::string> download_model(
  const ModelEntry & model, const std::string & directory, const DownloadAbort & abort,
  std::string & error);

// Where to look for models, and whether to download them
struct ModelSearch
{
  // Folder of downloaded models; empty for none
  std::string cache_dir;
  // Download models that are neither installed nor in cache_dir, into cache_dir
  bool download = false;
  // Where to download them from; nullptr for the installed sources
  const ModelSources * sources = nullptr;
  // Passed to download_model()
  DownloadAbort abort;
};

// The file of a model: name as is if it is a path (it has a '/' or ends in .bin), else
// ggml-NAME.bin among the models whisper_cpp_vendor installs, or in search.cache_dir, or
// downloaded into search.cache_dir. Returns nullopt, with the reason in error, if there is no
// such file.
std::optional<std::string> find_model(
  const std::string & name, const ModelSearch & search, std::string & error);

}  // namespace audio2_whisper_stt

#endif  // MODELSTORE_HPP_
