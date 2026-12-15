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

#include "ModelCatalog.hpp"

#include <curl/curl.h>
#include <openssl/evp.h>
#ifdef _WIN32
#include <process.h>
#define getpid _getpid
#else
#include <unistd.h>
#endif

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <set>
#include <sstream>

#include "audio2_stream/ament_index.hpp"
#include "rclcpp/logging.hpp"

namespace audio2_sherpa_stt
{

namespace fs = std::filesystem;

namespace
{

const rclcpp::Logger & catalog_logger()
{
  static const rclcpp::Logger logger = rclcpp::get_logger("audio2_sherpa_stt");
  return logger;
}

std::string megabytes(std::uint64_t bytes)
{
  char text[32];
  std::snprintf(text, sizeof(text), "%.0f MB", static_cast<double>(bytes) / 1e6);
  return text;
}

std::optional<fs::path> vendor_share(std::string & error)
{
  try {
    return audio2_stream::ament_index::package_share_path("sherpa_onnx_vendor");
  } catch (const std::exception & e) {
    error = std::string("cannot find sherpa_onnx_vendor: ") + e.what();
    return std::nullopt;
  }
}

std::string trim(const std::string & text)
{
  const auto begin = text.find_first_not_of(" \t\r\n");
  if (begin == std::string::npos) {
    return "";
  }
  return text.substr(begin, text.find_last_not_of(" \t\r\n") - begin + 1);
}

bool is_sha256(const std::string & text)
{
  return text.size() == 64 && text.find_first_not_of("0123456789abcdef") == std::string::npos;
}

fs::path expand_home(const std::string & path)
{
  if (path.rfind("~/", 0) == 0) {
#ifdef _WIN32
    if (const char * home = std::getenv("USERPROFILE")) {
#else
    if (const char * home = std::getenv("HOME")) {
#endif
      return fs::path(home) / path.substr(2);
    }
  }
  return path;
}

// The files each kind of model needs. offline-moonshine is checked on its own, since it has two
// versions.
const std::map<std::string, std::set<std::string>> & kind_roles()
{
  static const std::map<std::string, std::set<std::string>> roles = {
    {"online-transducer", {"encoder", "decoder", "joiner", "tokens"}},
    {"online-zipformer2-ctc", {"model", "tokens"}},
    {"online-paraformer", {"encoder", "decoder", "tokens"}},
    {"offline-moonshine", {}},
    {"offline-transducer", {"encoder", "decoder", "joiner", "tokens"}},
    {"offline-nemo-transducer", {"encoder", "decoder", "joiner", "tokens"}},
    {"offline-nemo-ctc", {"model", "tokens"}},
    {"offline-whisper", {"encoder", "decoder", "tokens"}},
    {"offline-sense-voice", {"model", "tokens"}},
    {"offline-paraformer", {"model", "tokens"}},
    {"vad-silero", {"model"}},
    {"tts-pocket", {"lm_flow", "lm_main", "encoder", "decoder", "text_conditioner", "vocab_json",
        "token_scores_json"}},
  };
  return roles;
}

std::string join(const std::set<std::string> & names)
{
  std::string text;
  for (const auto & name : names) {
    text += (text.empty() ? "" : " ") + name;
  }
  return text;
}

void initialize_curl()
{
  static std::once_flag initialized;
  std::call_once(initialized, [] {curl_global_init(CURL_GLOBAL_DEFAULT);});
}

// State of one download, for libcurl's callbacks
struct Transfer
{
  std::ofstream out;
  EVP_MD_CTX * digest = nullptr;
  std::uint64_t received = 0;
  std::uint64_t expected = 0;
  const DownloadAbort * abort = nullptr;
  bool aborted = false;
  bool too_large = false;
  std::string name;
  std::chrono::steady_clock::time_point last_report = std::chrono::steady_clock::now();
};

size_t write_data(char * data, size_t size, size_t count, void * user)
{
  auto & transfer = *static_cast<Transfer *>(user);
  const size_t bytes = size * count;
  transfer.received += bytes;
  if (transfer.received > transfer.expected) {
    transfer.too_large = true;
    return 0;  // Fails the transfer
  }
  transfer.out.write(data, static_cast<std::streamsize>(bytes));
  EVP_DigestUpdate(transfer.digest, data, bytes);
  return transfer.out ? bytes : 0;
}

int progress(void * user, curl_off_t, curl_off_t, curl_off_t, curl_off_t)
{
  auto & transfer = *static_cast<Transfer *>(user);
  if (*transfer.abort && (*transfer.abort)(transfer.received)) {
    transfer.aborted = true;
    return 1;  // Fails the transfer
  }
  const auto now = std::chrono::steady_clock::now();
  if (now - transfer.last_report >= std::chrono::seconds(10)) {
    transfer.last_report = now;
    RCLCPP_INFO(catalog_logger(), "Downloading %s: %s of %s", transfer.name.c_str(),
      megabytes(transfer.received).c_str(), megabytes(transfer.expected).c_str());
  }
  return 0;
}

std::string hex(const unsigned char * bytes, unsigned int length)
{
  static const char digits[] = "0123456789abcdef";
  std::string text;
  for (unsigned int i = 0; i < length; ++i) {
    text += digits[bytes[i] >> 4];
    text += digits[bytes[i] & 0xf];
  }
  return text;
}

// A file that is there, with the size expected (if one is)
bool usable(const fs::path & path, const ModelFile & file)
{
  std::error_code ec;
  if (!fs::is_regular_file(path, ec)) {
    return false;
  }
  return file.size == 0 || fs::file_size(path, ec) == file.size;
}

}  // namespace

const ModelFile * ModelInfo::file(const std::string & role) const
{
  for (const auto & f : files) {
    if (f.role == role) {
      return &f;
    }
  }
  return nullptr;
}

std::vector<std::string> ModelInfo::voices() const
{
  const std::string prefix = VOICE_ROLE_PREFIX;
  std::vector<std::string> names;
  for (const auto & f : files) {
    if (f.role.rfind(prefix, 0) == 0) {
      names.push_back(f.role.substr(prefix.size()));
    }
  }
  return names;
}

std::uint64_t ModelInfo::size() const
{
  std::uint64_t total = 0;
  for (const auto & f : files) {
    total += f.size;
  }
  return total;
}

const std::vector<std::string> & known_kinds()
{
  static const std::vector<std::string> kinds = [] {
      std::vector<std::string> names;
      for (const auto & entry : kind_roles()) {
        names.push_back(entry.first);
      }
      return names;
    }();
  return kinds;
}

std::optional<std::string> check_model(const ModelInfo & model)
{
  const std::string prefix = "model " + model.name + ": ";
  const auto kind = kind_roles().find(model.kind);
  if (kind == kind_roles().end()) {
    std::string kinds;
    for (const auto & name : known_kinds()) {
      kinds += (kinds.empty() ? "" : ", ") + name;
    }
    return prefix + "unknown kind " + model.kind + "; the kinds are " + kinds;
  }
  std::set<std::string> roles;
  for (const auto & f : model.files) {
    if (f.role.rfind(VOICE_ROLE_PREFIX, 0) == 0) {
      if (!model.is_tts()) {
        return prefix + "only speech synthesis models have voices";
      }
      continue;
    }
    if (!roles.insert(f.role).second) {
      return prefix + "two files are given as " + f.role;
    }
  }
  std::set<std::string> needed = kind->second;
  if (model.kind == "offline-moonshine") {
    // Version 2 has a merged decoder; version 1, a preprocessor and two decoders
    needed = roles.count("merged_decoder") ?
      std::set<std::string>{"encoder", "merged_decoder", "tokens"} :
    std::set<std::string>{"preprocessor", "encoder", "uncached_decoder", "cached_decoder",
      "tokens"};
  }
  if (roles != needed) {
    return prefix + "a model of kind " + model.kind + " needs the files " + join(needed) +
           ", not " + join(roles);
  }
  if (model.url.empty() == model.dir.empty()) {
    return prefix + "give either a url or a dir";
  }
  for (const auto & f : model.files) {
    // A voice that is a file of your own (absolute) is not downloaded
    const bool local = f.url.empty() && fs::path(f.name).is_absolute();
    if (!model.url.empty() && !local && (!is_sha256(f.sha256) || f.size == 0)) {
      return prefix + "file " + f.name + " needs its SHA256 and size, to be downloaded";
    }
  }
  return std::nullopt;
}

std::optional<ModelCatalog> ModelCatalog::parse(
  const std::string & text, const std::string & base_dir, std::string & error)
{
  ModelCatalog catalog;
  std::istringstream lines(text);
  std::string line;
  int number = 0;
  auto fail = [&](const std::string & why) {
      error = "line " + std::to_string(number) + " of the model catalog: " + why + ": " +
        trim(line);
      return std::nullopt;
    };
  while (std::getline(lines, line)) {
    ++number;
    std::istringstream fields(line);
    std::string key;
    if (!(fields >> key) || key[0] == '#') {
      continue;
    }
    std::vector<std::string> values;
    for (std::string value; fields >> value; ) {
      values.push_back(value);
    }
    const auto rest = [&] {
        std::string all;
        for (const auto & value : values) {
          all += (all.empty() ? "" : " ") + value;
        }
        return all;
      };

    if (key == "model") {
      if (values.size() != 2) {
        return fail("expected model NAME KIND");
      }
      if (catalog.find(values[0])) {
        return fail("model " + values[0] + " is given twice");
      }
      catalog.models.emplace_back();
      catalog.models.back().name = values[0];
      catalog.models.back().kind = values[1];
      continue;
    }
    if (key == "default") {
      if (values.size() != 1) {
        return fail("expected default NAME");
      }
      catalog.default_model = values[0];
      continue;
    }
    if (catalog.models.empty()) {
      return fail("expected a model line first");
    }
    ModelInfo & model = catalog.models.back();
    if (key == "url" && values.size() == 1) {
      model.url = values[0];
      while (!model.url.empty() && model.url.back() == '/') {
        model.url.pop_back();
      }
    } else if (key == "dir" && values.size() == 1) {
      fs::path dir = expand_home(values[0]);
      if (dir.is_relative() && !base_dir.empty()) {
        dir = fs::path(base_dir) / dir;
      }
      model.dir = dir.lexically_normal().string();
    } else if (key == "bpe_vocab" && values.size() == 1) {
      fs::path vocab = expand_home(values[0]);
      if (vocab.is_relative() && !base_dir.empty()) {
        vocab = fs::path(base_dir) / vocab;
      }
      model.bpe_vocab = vocab.lexically_normal().string();
    } else if (key == "voice" && (values.size() == 2 || values.size() == 4)) {
      ModelFile file;
      if (values[0].find_first_not_of(
          "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789._-") !=
        std::string::npos)
      {
        return fail("a voice name may have only letters, digits, '.', '_' and '-'");
      }
      file.role = VOICE_ROLE_PREFIX + values[0];
      if (model.file(file.role)) {
        return fail("voice " + values[0] + " is given twice");
      }
      if (values.size() == 4) {
        if (!is_sha256(values[2]) || values[3].find_first_not_of("0123456789") !=
          std::string::npos)
        {
          return fail("expected voice NAME URL SHA256 SIZE, or voice NAME PATH");
        }
        file.url = values[1];
        file.name = "voices/" + values[0] + ".wav";
        file.sha256 = values[2];
        file.size = std::stoull(values[3]);
      } else {
        fs::path path = expand_home(values[1]);
        if (path.is_relative() && !base_dir.empty()) {
          path = fs::path(base_dir) / path;
        }
        path = fs::absolute(path).lexically_normal();
        file.name = path.string();
      }
      model.files.push_back(file);
    } else if (key == "file" && (values.size() == 2 || values.size() == 4)) {
      ModelFile file;
      file.role = values[0];
      file.name = values[1];
      if (values.size() == 4) {
        if (!is_sha256(values[2]) || values[3].find_first_not_of("0123456789") !=
          std::string::npos)
        {
          return fail("expected file ROLE FILE SHA256 SIZE");
        }
        file.sha256 = values[2];
        file.size = std::stoull(values[3]);
      }
      if (file.name.find("..") != std::string::npos || file.name.front() == '/') {
        return fail("a file must be in the model's folder");
      }
      model.files.push_back(file);
    } else if (key == "language" && !values.empty()) {
      model.languages.insert(model.languages.end(), values.begin(), values.end());
    } else if (key == "license" && !values.empty()) {
      model.license = rest();
    } else if (key == "about" && !values.empty()) {
      model.about = rest();
    } else {
      return fail("not understood");
    }
  }
  for (const auto & model : catalog.models) {
    if (auto problem = check_model(model)) {
      error = "in the model catalog, " + *problem;
      return std::nullopt;
    }
  }
  return catalog;
}

std::optional<ModelCatalog> ModelCatalog::read(const std::string & path, std::string & error)
{
  const fs::path file = expand_home(path);
  std::ifstream in(file);
  if (!in) {
    error = "cannot read the model catalog " + file.string();
    return std::nullopt;
  }
  std::ostringstream text;
  text << in.rdbuf();
  auto catalog = parse(text.str(), file.parent_path().string(), error);
  if (!catalog) {
    error += " (" + file.string() + ")";
  }
  return catalog;
}

std::optional<ModelCatalog> ModelCatalog::installed(std::string & error)
{
  auto share = vendor_share(error);
  if (!share) {
    return std::nullopt;
  }
  return read((*share / "models.txt").string(), error);
}

void ModelCatalog::merge(const ModelCatalog & other)
{
  for (const auto & model : other.models) {
    auto same = std::find_if(models.begin(), models.end(),
        [&model](const ModelInfo & m) {return m.name == model.name;});
    if (same != models.end()) {
      *same = model;
    } else {
      models.push_back(model);
    }
  }
  if (!other.default_model.empty()) {
    default_model = other.default_model;
  }
}

const ModelInfo * ModelCatalog::find(const std::string & name) const
{
  for (const auto & model : models) {
    if (model.name == name) {
      return &model;
    }
  }
  return nullptr;
}

std::string ModelCatalog::names(bool tts) const
{
  std::string text;
  for (const auto & model : models) {
    if (!model.is_vad() && model.is_tts() == tts) {
      text += (text.empty() ? "" : ", ") + model.name;
    }
  }
  return text.empty() ? "none" : text;
}

std::string default_model()
{
  std::string error;
  auto catalog = ModelCatalog::installed(error);
  return catalog && !catalog->default_model.empty() ? catalog->default_model : DEFAULT_MODEL;
}

std::optional<std::string> download_file(
  const std::string & url, const ModelFile & file, const std::string & path,
  const DownloadAbort & abort, std::string & error)
{
  const fs::path target = path;
  std::error_code ec;
  fs::create_directories(target.parent_path(), ec);
  if (ec) {
    error = "cannot create the folder " + target.parent_path().string() + ": " + ec.message();
    return std::nullopt;
  }
  // Named for this process, so that two processes downloading the same file do not mix
  const fs::path partial = target.string() + ".part" + std::to_string(::getpid());

  Transfer transfer;
  transfer.out.open(partial, std::ios::binary | std::ios::trunc);
  if (!transfer.out) {
    error = "cannot write " + partial.string();
    return std::nullopt;
  }
  std::unique_ptr<EVP_MD_CTX, decltype(& EVP_MD_CTX_free)> digest(EVP_MD_CTX_new(),
    EVP_MD_CTX_free);
  EVP_DigestInit_ex(digest.get(), EVP_sha256(), nullptr);
  transfer.digest = digest.get();
  transfer.expected = file.size;
  transfer.abort = &abort;
  transfer.name = file.name;

  initialize_curl();
  char curl_error[CURL_ERROR_SIZE] = "";
  std::unique_ptr<CURL, decltype(& curl_easy_cleanup)> curl(curl_easy_init(), curl_easy_cleanup);
  curl_easy_setopt(curl.get(), CURLOPT_URL, url.c_str());
  curl_easy_setopt(curl.get(), CURLOPT_USERAGENT, "audio2_sherpa_stt");
  curl_easy_setopt(curl.get(), CURLOPT_ERRORBUFFER, curl_error);
  curl_easy_setopt(curl.get(), CURLOPT_CONNECTTIMEOUT, 30L);
  // Give up on a connection that stalls for a minute
  curl_easy_setopt(curl.get(), CURLOPT_LOW_SPEED_LIMIT, 1L);
  curl_easy_setopt(curl.get(), CURLOPT_LOW_SPEED_TIME, 60L);
  curl_easy_setopt(curl.get(), CURLOPT_FOLLOWLOCATION, 1L);
  curl_easy_setopt(curl.get(), CURLOPT_FAILONERROR, 1L);
  curl_easy_setopt(curl.get(), CURLOPT_WRITEFUNCTION, write_data);
  curl_easy_setopt(curl.get(), CURLOPT_WRITEDATA, &transfer);
  curl_easy_setopt(curl.get(), CURLOPT_NOPROGRESS, 0L);
  curl_easy_setopt(curl.get(), CURLOPT_XFERINFOFUNCTION, progress);
  curl_easy_setopt(curl.get(), CURLOPT_XFERINFODATA, &transfer);

  RCLCPP_INFO(catalog_logger(), "Downloading %s (%s) from %s", file.name.c_str(),
    megabytes(file.size).c_str(), url.c_str());
  const CURLcode result = curl_easy_perform(curl.get());
  transfer.out.close();

  unsigned char hash[EVP_MAX_MD_SIZE];
  unsigned int hash_length = 0;
  EVP_DigestFinal_ex(digest.get(), hash, &hash_length);
  const std::string prefix = "cannot download " + url + ": ";
  if (transfer.aborted) {
    error = "download of " + url + " was interrupted";
  } else if (transfer.too_large) {
    error = prefix + "it is larger than the " + std::to_string(file.size) + " bytes expected";
  } else if (result != CURLE_OK) {
    error = prefix + (curl_error[0] ? curl_error : curl_easy_strerror(result));
  } else if (transfer.received != file.size) {
    error = prefix + "received " + std::to_string(transfer.received) + " bytes, not " +
      std::to_string(file.size);
  } else if (hex(hash, hash_length) != file.sha256) {
    error = prefix + "its SHA256 is " + hex(hash, hash_length) + ", not " + file.sha256;
  } else {
    fs::rename(partial, target, ec);
    if (!ec) {
      return target.string();
    }
    error = "cannot rename " + partial.string() + " to " + target.string() + ": " +
      ec.message();
  }
  fs::remove(partial, ec);
  return std::nullopt;
}

std::optional<ModelPaths> find_model(
  const ModelInfo & model, const ModelSearch & search, std::string & error)
{
  ModelPaths paths;
  if (!model.dir.empty()) {
    for (const auto & file : model.files) {
      const fs::path path = fs::path(model.dir) / file.name;
      if (!usable(path, file)) {
        error = "model " + model.name + ": file " + path.string() +
          (fs::exists(path) ? " is not the size given" : " does not exist");
        return std::nullopt;
      }
      paths[file.role] = path.string();
    }
    return paths;
  }

  fs::path installed = search.installed_dir;
  if (installed.empty()) {
    auto share = vendor_share(error);
    if (!share) {
      return std::nullopt;
    }
    installed = *share / "models";
  }
  const fs::path cached = search.cache_dir.empty() ? fs::path() :
    fs::path(search.cache_dir) / model.name;

  // A file's place in a model directory; its name may hold '/', which Windows paths spell '\'
  const auto in = [](const fs::path & dir, const std::string & name) {
      return (dir / name).make_preferred();
    };
  std::vector<const ModelFile *> missing;
  for (const auto & file : model.files) {
    if (fs::path(file.name).is_absolute()) {
      // A voice of your own
      if (!usable(file.name, file)) {
        error = "model " + model.name + ": file " + file.name + " does not exist";
        return std::nullopt;
      }
      paths[file.role] = file.name;
    } else if (usable(in(installed / model.name, file.name), file)) {
      paths[file.role] = in(installed / model.name, file.name).string();
    } else if (!cached.empty() && usable(in(cached, file.name), file)) {
      paths[file.role] = in(cached, file.name).string();
    } else {
      missing.push_back(&file);
    }
  }
  if (missing.empty()) {
    return paths;
  }

  if (!search.download || cached.empty()) {
    error = "model " + model.name + " is neither installed nor downloaded (" +
      (cached.empty() ? std::string("there is no cache_dir") :
      "it would be in " + cached.string()) + "), and downloads are off: download it with "
      "\"ros2 run audio2_sherpa_stt download_models " + model.name + "\"";
    return std::nullopt;
  }
  std::uint64_t bytes = 0;
  for (const auto * file : missing) {
    bytes += file->size;
  }
  RCLCPP_INFO(catalog_logger(), "Downloading model %s (%s) into %s", model.name.c_str(),
    megabytes(bytes).c_str(), cached.string().c_str());
  for (const auto * file : missing) {
    auto path = download_file(file->url.empty() ? model.url + "/" + file->name : file->url, *file,
        in(cached, file->name).string(), search.abort, error);
    if (!path) {
      error = "model " + model.name + ": " + error;
      return std::nullopt;
    }
    paths[file->role] = *path;
  }
  RCLCPP_INFO(catalog_logger(), "Downloaded model %s", model.name.c_str());
  return paths;
}

}  // namespace audio2_sherpa_stt
