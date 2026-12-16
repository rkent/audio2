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

#include "ModelStore.hpp"

#include <curl/curl.h>
#include <openssl/evp.h>
#include <fcntl.h>
#ifdef _WIN32
#include <io.h>
#include <process.h>
#define getpid _getpid
#else
#include <unistd.h>
#endif

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <sstream>
#include <vector>

#include "audio2_stream/ament_index.hpp"
#include "rclcpp/logging.hpp"

namespace audio2_whisper_stt
{

namespace fs = std::filesystem;

namespace
{

const rclcpp::Logger & store_logger()
{
  static const rclcpp::Logger logger = rclcpp::get_logger("audio2_whisper_stt");
  return logger;
}

// Write the file's data to the disk. Without this, a file renamed into place after a download
// can be left short, or empty, by a power loss soon after: the rename reaches the disk before
// the data does.
bool sync_file(const fs::path & path)
{
#ifdef _WIN32
  // _commit (FlushFileBuffers) needs the file open for writing
  const int fd = _wopen(path.c_str(), _O_RDWR | _O_BINARY);
  if (fd < 0) {
    return false;
  }
  const bool synced = _commit(fd) == 0;
  _close(fd);
#else
  const int fd = ::open(path.c_str(), O_RDONLY);
  if (fd < 0) {
    return false;
  }
  const bool synced = ::fsync(fd) == 0;
  ::close(fd);
#endif
  return synced;
}

// Write a folder's entries, such as a file just renamed into it, to the disk. Best effort, and
// nothing to do on Windows, where a folder cannot be opened this way.
void sync_directory(const fs::path & path)
{
#ifndef _WIN32
  const int fd = ::open(path.c_str(), O_RDONLY);
  if (fd >= 0) {
    ::fsync(fd);
    ::close(fd);
  }
#else
  (void)path;
#endif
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
    return audio2_stream::ament_index::package_share_path("whisper_cpp_vendor");
  } catch (const std::exception & e) {
    error = std::string("cannot find whisper_cpp_vendor: ") + e.what();
    return std::nullopt;
  }
}

// The names of the models in a folder (files ggml-NAME.bin), less voice activity detectors
std::vector<std::string> models_in(const fs::path & folder)
{
  std::vector<std::string> names;
  std::error_code ec;
  for (const auto & entry : fs::directory_iterator(folder, ec)) {
    const std::string file = entry.path().filename().string();
    if (file.rfind("ggml-", 0) == 0 && entry.path().extension() == ".bin" &&
      file.find("silero") == std::string::npos)
    {
      names.push_back(file.substr(5, file.size() - 9));
    }
  }
  std::sort(names.begin(), names.end());
  return names;
}

std::string join(const std::vector<std::string> & names)
{
  std::string text;
  for (const auto & name : names) {
    text += (text.empty() ? "" : ", ") + name;
  }
  return text.empty() ? "none" : text;
}

bool is_sha256(const std::string & text)
{
  return text.size() == 64 && text.find_first_not_of("0123456789abcdef") == std::string::npos;
}

std::string trim(const std::string & text)
{
  const auto begin = text.find_first_not_of(" \t\r\n");
  if (begin == std::string::npos) {
    return "";
  }
  return text.substr(begin, text.find_last_not_of(" \t\r\n") - begin + 1);
}

void initialize_curl()
{
  static std::once_flag initialized;
  std::call_once(initialized, [] {curl_global_init(CURL_GLOBAL_DEFAULT);});
}

using CurlHandle = std::unique_ptr<CURL, decltype(&curl_easy_cleanup)>;

// A handle with the options every request uses
CurlHandle new_request(const std::string & url, char * error_buffer)
{
  initialize_curl();
  CurlHandle curl(curl_easy_init(), curl_easy_cleanup);
  curl_easy_setopt(curl.get(), CURLOPT_URL, url.c_str());
  curl_easy_setopt(curl.get(), CURLOPT_USERAGENT, "audio2_whisper_stt");
  curl_easy_setopt(curl.get(), CURLOPT_ERRORBUFFER, error_buffer);
  curl_easy_setopt(curl.get(), CURLOPT_CONNECTTIMEOUT, 30L);
  // Give up on a connection that stalls for a minute
  curl_easy_setopt(curl.get(), CURLOPT_LOW_SPEED_LIMIT, 1L);
  curl_easy_setopt(curl.get(), CURLOPT_LOW_SPEED_TIME, 60L);
  return curl;
}

// The headers of a reply that look_up_model() reads
struct LinkedHeaders
{
  std::string etag;
  std::string size;
};

size_t read_header(char * data, size_t size, size_t count, void * user)
{
  auto & headers = *static_cast<LinkedHeaders *>(user);
  const std::string line(data, size * count);
  const auto colon = line.find(':');
  if (colon != std::string::npos) {
    std::string name = line.substr(0, colon);
    std::transform(name.begin(), name.end(), name.begin(),
      [](unsigned char c) {return static_cast<char>(std::tolower(c));});
    std::string value = trim(line.substr(colon + 1));
    if (name == "x-linked-etag") {
      value.erase(std::remove(value.begin(), value.end(), '"'), value.end());
      headers.etag = value;
    } else if (name == "x-linked-size") {
      headers.size = value;
    }
  }
  return size * count;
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
    RCLCPP_INFO(store_logger(), "Downloading whisper model %s: %s of %s",
      transfer.name.c_str(), megabytes(transfer.received).c_str(),
      megabytes(transfer.expected).c_str());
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

}  // namespace

std::optional<ModelSources> ModelSources::parse(const std::string & text, std::string & error)
{
  ModelSources sources;
  std::istringstream lines(text);
  std::string line;
  while (std::getline(lines, line)) {
    std::istringstream fields(line);
    std::string key, value, extra;
    if (!(fields >> key) || key[0] == '#') {
      continue;
    }
    if (!(fields >> value) || (fields >> extra) ||
      (key != "models" && key != "vad" && key != "list" && key != "default"))
    {
      error = "malformed line in the model sources: " + line;
      return std::nullopt;
    }
    (key == "models" ? sources.models : key == "vad" ? sources.vad :
    key == "list" ? sources.list : sources.default_model) = value;
  }
  if (sources.models.empty() || sources.vad.empty()) {
    error = "the model sources give no models or no vad URL";
    return std::nullopt;
  }
  return sources;
}

std::optional<ModelSources> ModelSources::installed(std::string & error)
{
  auto share = vendor_share(error);
  if (!share) {
    return std::nullopt;
  }
  const fs::path path = *share / "model_sources.txt";
  std::ifstream in(path);
  if (!in) {
    error = "cannot read " + path.string();
    return std::nullopt;
  }
  std::ostringstream text;
  text << in.rdbuf();
  auto sources = parse(text.str(), error);
  if (!sources) {
    error += " (" + path.string() + ")";
  }
  return sources;
}

std::string default_model()
{
  std::string error;
  auto sources = ModelSources::installed(error);
  return sources && !sources->default_model.empty() ? sources->default_model : DEFAULT_MODEL;
}

std::string ModelSources::url_of(const std::string & name) const
{
  return (name.rfind("silero-", 0) == 0 ? vad : models) + "/ggml-" + name + ".bin";
}

std::optional<ModelEntry> look_up_model(
  const std::string & name, const ModelSources & sources, std::string & error)
{
  ModelEntry entry;
  entry.name = name;
  entry.url = sources.url_of(name);
  char curl_error[CURL_ERROR_SIZE] = "";
  CurlHandle curl = new_request(entry.url, curl_error);
  LinkedHeaders headers;
  // The headers are on the reply itself (for Hugging Face, a redirect), so do not follow it
  curl_easy_setopt(curl.get(), CURLOPT_NOBODY, 1L);
  curl_easy_setopt(curl.get(), CURLOPT_FOLLOWLOCATION, 0L);
  curl_easy_setopt(curl.get(), CURLOPT_HEADERFUNCTION, read_header);
  curl_easy_setopt(curl.get(), CURLOPT_HEADERDATA, &headers);
  const CURLcode result = curl_easy_perform(curl.get());
  long status = 0;  // NOLINT(runtime/int): curl gives the response code as a long
  curl_easy_getinfo(curl.get(), CURLINFO_RESPONSE_CODE, &status);

  const std::string prefix = "cannot look up whisper model " + name + " at " + entry.url + ": ";
  if (result != CURLE_OK) {
    error = prefix + (curl_error[0] ? curl_error : curl_easy_strerror(result));
    return std::nullopt;
  }
  if (status == 404) {
    error = "there is no whisper model " + name + " to download";
    if (!sources.list.empty()) {
      error += ". The models are listed at " + sources.list;
    }
    return std::nullopt;
  }
  if (status >= 400) {
    error = prefix + "HTTP status " + std::to_string(status);
    return std::nullopt;
  }
  if (!is_sha256(headers.etag) || headers.size.empty() ||
    headers.size.find_first_not_of("0123456789") != std::string::npos)
  {
    error = prefix + "the server did not give its SHA256 and size (X-Linked-Etag and "
      "X-Linked-Size), so it cannot be checked";
    return std::nullopt;
  }
  entry.sha256 = headers.etag;
  entry.size = std::stoull(headers.size);
  return entry;
}

std::optional<std::string> download_model(
  const ModelEntry & model, const std::string & directory, const DownloadAbort & abort,
  std::string & error)
{
  std::error_code ec;
  fs::create_directories(directory, ec);
  if (ec) {
    error = "cannot create the folder " + directory + " for whisper models: " + ec.message();
    return std::nullopt;
  }
  const fs::path target = fs::path(directory) / ("ggml-" + model.name + ".bin");
  // Named for this process, so that two processes downloading the same model do not mix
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
  transfer.expected = model.size;
  transfer.abort = &abort;
  transfer.name = model.name;

  char curl_error[CURL_ERROR_SIZE] = "";
  CurlHandle curl = new_request(model.url, curl_error);
  curl_easy_setopt(curl.get(), CURLOPT_FOLLOWLOCATION, 1L);
  curl_easy_setopt(curl.get(), CURLOPT_FAILONERROR, 1L);
  curl_easy_setopt(curl.get(), CURLOPT_WRITEFUNCTION, write_data);
  curl_easy_setopt(curl.get(), CURLOPT_WRITEDATA, &transfer);
  curl_easy_setopt(curl.get(), CURLOPT_NOPROGRESS, 0L);
  curl_easy_setopt(curl.get(), CURLOPT_XFERINFOFUNCTION, progress);
  curl_easy_setopt(curl.get(), CURLOPT_XFERINFODATA, &transfer);

  RCLCPP_INFO(store_logger(), "Downloading whisper model %s (%s) from %s into %s",
    model.name.c_str(), megabytes(model.size).c_str(), model.url.c_str(), directory.c_str());
  const CURLcode result = curl_easy_perform(curl.get());
  transfer.out.close();

  unsigned char hash[EVP_MAX_MD_SIZE];
  unsigned int hash_length = 0;
  EVP_DigestFinal_ex(digest.get(), hash, &hash_length);
  const std::string prefix = "cannot download whisper model " + model.name + " from " +
    model.url + ": ";
  if (transfer.aborted) {
    error = "download of whisper model " + model.name + " was interrupted";
  } else if (transfer.too_large) {
    error = prefix + "it is larger than the " + std::to_string(model.size) + " bytes expected";
  } else if (!transfer.out) {
    // Writing failed, as it can when the disk is full, perhaps only when the file was closed
    error = prefix + "cannot write " + partial.string();
  } else if (result != CURLE_OK) {
    error = prefix + (curl_error[0] ? curl_error : curl_easy_strerror(result));
  } else if (transfer.received != model.size) {
    error = prefix + "received " + std::to_string(transfer.received) + " bytes, not " +
      std::to_string(model.size);
  } else if (hex(hash, hash_length) != model.sha256) {
    error = prefix + "its SHA256 is " + hex(hash, hash_length) + ", not " + model.sha256;
  } else if (!sync_file(partial)) {
    error = prefix + "cannot write " + partial.string() + " to the disk";
  } else {
    fs::rename(partial, target, ec);
    if (!ec) {
      sync_directory(directory);
      RCLCPP_INFO(store_logger(), "Downloaded whisper model %s", model.name.c_str());
      return target.string();
    }
    error = "cannot rename " + partial.string() + " to " + target.string() + ": " +
      ec.message();
  }
  fs::remove(partial, ec);
  return std::nullopt;
}

std::optional<std::string> find_model(
  const std::string & name, const ModelSearch & search, std::string & error)
{
  const bool is_path = name.find_first_of("/\\") != std::string::npos ||
    (name.size() > 4 && name.compare(name.size() - 4, 4, ".bin") == 0);
  std::error_code ec;
  if (is_path) {
    fs::path path = name;
    if (name.rfind("~/", 0) == 0) {
#ifdef _WIN32
      if (const char * home = std::getenv("USERPROFILE")) {
#else
      if (const char * home = std::getenv("HOME")) {
#endif
        path = fs::path(home) / name.substr(2);
      }
    }
    if (fs::is_regular_file(path, ec)) {
      return path.string();
    }
    error = "model file " + path.string() + " does not exist";
    return std::nullopt;
  }

  const std::string file = "ggml-" + name + ".bin";
  auto share = vendor_share(error);
  if (!share) {
    return std::nullopt;
  }
  const fs::path installed = *share / "models";
  if (fs::is_regular_file(installed / file, ec)) {
    return (installed / file).string();
  }
  const fs::path cached = fs::path(search.cache_dir) / file;
  if (!search.cache_dir.empty() && fs::is_regular_file(cached, ec)) {
    return cached.string();
  }

  if (search.download && !search.cache_dir.empty()) {
    std::optional<ModelSources> installed_sources;
    const ModelSources * sources = search.sources;
    if (!sources) {
      installed_sources = ModelSources::installed(error);
      if (!installed_sources) {
        return std::nullopt;
      }
      sources = &*installed_sources;
    }
    auto entry = look_up_model(name, *sources, error);
    if (!entry) {
      return std::nullopt;
    }
    return download_model(*entry, search.cache_dir, search.abort, error);
  }

  error = "there is no whisper model " + name + ". Installed models: " +
    join(models_in(installed));
  if (!search.cache_dir.empty()) {
    error += "; downloaded, in " + search.cache_dir + ": " + join(models_in(search.cache_dir));
  }
  error += ". Downloads are off: download it with "
    "\"ros2 run audio2_whisper_stt download_models " + name + "\", or give the path of a "
    "model file";
  return std::nullopt;
}

}  // namespace audio2_whisper_stt
