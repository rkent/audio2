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

#ifndef MODELCATALOG_HPP_
#define MODELCATALOG_HPP_

// The catalog of sherpa-onnx models, for speech recognition and speech synthesis, and finding
// and downloading their files. Internal to audio2_sherpa_stt.

#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace audio2_sherpa_stt
{

// The model the engine uses unless told otherwise. sherpa_onnx_vendor may install others, the
// first of which is then the default (see default_model()).
constexpr const char * DEFAULT_MODEL = "moonshine-tiny-en";
constexpr const char * DEFAULT_VAD_MODEL = "silero-vad";
// The speech synthesis model the text-to-speech engine uses unless told otherwise
constexpr const char * DEFAULT_TTS_MODEL = "pocket-tts-en";
// The role of a model's voice NAME (voice lines of the catalog) among its files
constexpr const char * VOICE_ROLE_PREFIX = "voice:";
// Folder of downloaded models, relative to the working directory, as for the whisper models
constexpr const char * DEFAULT_CACHE_DIR = ".cache/sherpa_onnx";

// One file of a model
struct ModelFile
{
  // What it is to sherpa-onnx, such as encoder or tokens
  std::string role;
  // Its name, in the model's url or dir. A voice that is a file of your own has its absolute
  // path here.
  std::string name;
  // Its SHA256 and size; empty and 0 if not given (only for a model in a dir)
  std::string sha256;
  std::uint64_t size = 0;
  // Where it is downloaded from, if not the model's url (a voice); otherwise empty
  std::string url;
};

// A model, as the catalog describes it (models.txt in sherpa_onnx_vendor)
struct ModelInfo
{
  std::string name;
  // How sherpa-onnx runs it, such as online-transducer or offline-moonshine
  std::string kind;
  // Folder URL its files are downloaded from, or else the folder they are in
  std::string url;
  std::string dir;
  std::vector<ModelFile> files;
  // Languages it knows, such as en; empty if the catalog does not say
  std::vector<std::string> languages;
  std::string license;
  std::string about;
  // A SentencePiece vocabulary (each token and its score), for hotwords: the path from the
  // catalog's bpe_vocab line, made absolute; empty if it has none
  std::string bpe_vocab;

  // The file of a role, or nullptr
  const ModelFile * file(const std::string & role) const;
  // Streaming (online-*): the recognizer takes audio as it comes, and finds where speech ends
  bool streaming() const {return kind.rfind("online-", 0) == 0;}
  bool is_vad() const {return kind.rfind("vad-", 0) == 0;}
  // Speech synthesis (tts-*), rather than speech recognition
  bool is_tts() const {return kind.rfind("tts-", 0) == 0;}
  // The names of its voices (recordings a voice cloning model speaks like), in the catalog's
  // order: the first is its default
  std::vector<std::string> voices() const;
  // Total size of its files, in bytes
  std::uint64_t size() const;
};

// The kinds of model the engine can run
const std::vector<std::string> & known_kinds();

// Check that a model has a known kind, and the files it needs for it, and no others. Returns
// the reason it does not, or nullopt.
std::optional<std::string> check_model(const ModelInfo & model);

struct ModelCatalog
{
  std::vector<ModelInfo> models;
  // The model to use when none is named, if the catalog says
  std::string default_model;

  // Parse the text of a catalog. Relative dir paths are taken from base_dir. Returns nullopt,
  // with the reason in error, if it is malformed or a model does not pass check_model().
  static std::optional<ModelCatalog> parse(
    const std::string & text, const std::string & base_dir, std::string & error);
  // Read and parse a catalog file
  static std::optional<ModelCatalog> read(const std::string & path, std::string & error);
  // The catalog sherpa_onnx_vendor installs
  static std::optional<ModelCatalog> installed(std::string & error);

  // Add the models of another catalog, which replace any of the same name
  void merge(const ModelCatalog & other);
  // The model of a name, or nullptr
  const ModelInfo * find(const std::string & name) const;
  // The names of the speech recognition models, or with tts of the speech synthesis models, as
  // a list for messages
  std::string names(bool tts = false) const;
};

// The model to use when none is named: the first sherpa_onnx_vendor installed, if it installed
// any, else DEFAULT_MODEL
std::string default_model();

// Called while downloading, with the bytes received so far; returns true to stop
using DownloadAbort = std::function<bool (std::uint64_t received)>;

// Download url into path (its folder is created if need be). It is written to a temporary file,
// and renamed to path only once its size and SHA256 are those of file. Returns path, or nullopt
// with the reason in error.
std::optional<std::string> download_file(
  const std::string & url, const ModelFile & file, const std::string & path,
  const DownloadAbort & abort, std::string & error);

// Where to look for model files, and whether to download them
struct ModelSearch
{
  // Folder of downloaded models, which keeps each in a folder of its name; empty for none
  std::string cache_dir;
  // Download files that are neither installed nor in cache_dir, into cache_dir
  bool download = false;
  // Folder of installed models; empty for those of sherpa_onnx_vendor
  std::string installed_dir;
  // Passed to download_file()
  DownloadAbort abort;
};

// The files of a model, by role; a voice NAME's is VOICE_ROLE_PREFIX + NAME
using ModelPaths = std::map<std::string, std::string>;

// Find the files of a model: for a model with a dir, in it; otherwise each in installed_dir/NAME,
// or in cache_dir/NAME, or downloaded into cache_dir/NAME. A file found with the wrong size is
// taken as missing. Returns nullopt, with the reason in error, if a file is missing.
std::optional<ModelPaths> find_model(
  const ModelInfo & model, const ModelSearch & search, std::string & error);

}  // namespace audio2_sherpa_stt

#endif  // MODELCATALOG_HPP_
