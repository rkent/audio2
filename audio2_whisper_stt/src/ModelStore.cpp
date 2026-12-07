#include "ModelStore.hpp"

#include <curl/curl.h>
#include <openssl/evp.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <sstream>

#include "ament_index_cpp/get_package_share_directory.hpp"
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

std::string megabytes(std::uint64_t bytes)
{
  char text[32];
  std::snprintf(text, sizeof(text), "%.0f MB", static_cast<double>(bytes) / 1e6);
  return text;
}

std::optional<fs::path> vendor_share(std::string & error)
{
  try {
    return fs::path(ament_index_cpp::get_package_share_directory("whisper_cpp_vendor"));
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

std::optional<ModelCatalog> ModelCatalog::parse(const std::string & text, std::string & error)
{
  ModelCatalog catalog;
  std::istringstream lines(text);
  std::string line;
  std::string url;
  int number = 0;
  while (std::getline(lines, line)) {
    ++number;
    std::istringstream fields(line);
    std::string first;
    if (!(fields >> first) || first[0] == '#') {
      continue;
    }
    std::vector<std::string> rest;
    for (std::string field; fields >> field; ) {
      rest.push_back(field);
    }
    if (first == "url" && rest.size() == 1) {
      url = rest[0];
      continue;
    }
    ModelEntry entry;
    entry.name = first;
    bool ok = rest.size() == 2 && !url.empty() && rest[0].size() == 64 &&
      rest[0].find_first_not_of("0123456789abcdef") == std::string::npos &&
      rest[1].find_first_not_of("0123456789") == std::string::npos;
    if (ok) {
      entry.url = url + "/ggml-" + first + ".bin";
      entry.sha256 = rest[0];
      entry.size = std::stoull(rest[1]);
    }
    if (!ok || entry.size == 0) {
      error = "malformed line " + std::to_string(number) + " in the list of models: " + line;
      return std::nullopt;
    }
    catalog.entries_.push_back(std::move(entry));
  }
  return catalog;
}

std::optional<ModelCatalog> ModelCatalog::read(const std::string & path, std::string & error)
{
  std::ifstream in(path);
  if (!in) {
    error = "cannot read the list of models " + path;
    return std::nullopt;
  }
  std::ostringstream text;
  text << in.rdbuf();
  auto catalog = parse(text.str(), error);
  if (!catalog) {
    error += " (" + path + ")";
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

const ModelEntry * ModelCatalog::find(const std::string & name) const
{
  for (const auto & entry : entries_) {
    if (entry.name == name) {
      return &entry;
    }
  }
  return nullptr;
}

std::optional<std::string> download_model(
  const ModelEntry & model, const std::string & directory, const DownloadAbort & abort,
  std::string & error)
{
  static std::once_flag curl_initialized;
  std::call_once(curl_initialized, [] {curl_global_init(CURL_GLOBAL_DEFAULT);});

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

  std::unique_ptr<CURL, decltype(& curl_easy_cleanup)> curl(curl_easy_init(), curl_easy_cleanup);
  char curl_error[CURL_ERROR_SIZE] = "";
  curl_easy_setopt(curl.get(), CURLOPT_URL, model.url.c_str());
  curl_easy_setopt(curl.get(), CURLOPT_FOLLOWLOCATION, 1L);
  curl_easy_setopt(curl.get(), CURLOPT_FAILONERROR, 1L);
  curl_easy_setopt(curl.get(), CURLOPT_USERAGENT, "audio2_whisper_stt");
  curl_easy_setopt(curl.get(), CURLOPT_ERRORBUFFER, curl_error);
  curl_easy_setopt(curl.get(), CURLOPT_CONNECTTIMEOUT, 30L);
  // Give up on a connection that stalls for a minute
  curl_easy_setopt(curl.get(), CURLOPT_LOW_SPEED_LIMIT, 1L);
  curl_easy_setopt(curl.get(), CURLOPT_LOW_SPEED_TIME, 60L);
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
  } else if (result != CURLE_OK) {
    error = prefix + (curl_error[0] ? curl_error : curl_easy_strerror(result));
  } else if (transfer.received != model.size) {
    error = prefix + "received " + std::to_string(transfer.received) + " bytes, not " +
      std::to_string(model.size);
  } else if (hex(hash, hash_length) != model.sha256) {
    error = prefix + "its SHA256 is " + hex(hash, hash_length) + ", not " + model.sha256;
  } else {
    fs::rename(partial, target, ec);
    if (!ec) {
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
  const bool is_path = name.find('/') != std::string::npos ||
    (name.size() > 4 && name.compare(name.size() - 4, 4, ".bin") == 0);
  std::error_code ec;
  if (is_path) {
    fs::path path = name;
    if (name.rfind("~/", 0) == 0) {
      if (const char * home = std::getenv("HOME")) {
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
  if (!search.cache_dir.empty() && fs::is_regular_file(fs::path(search.cache_dir) / file, ec)) {
    return (fs::path(search.cache_dir) / file).string();
  }

  // Not found: download it, or say why not
  std::optional<ModelCatalog> installed_catalog;
  const ModelCatalog * catalog = search.catalog;
  std::string catalog_error;
  if (!catalog) {
    installed_catalog = ModelCatalog::installed(catalog_error);
    catalog = installed_catalog ? &*installed_catalog : nullptr;
  }
  const ModelEntry * entry = catalog ? catalog->find(name) : nullptr;
  if (entry && search.download && !search.cache_dir.empty()) {
    return download_model(*entry, search.cache_dir, search.abort, error);
  }

  error = "there is no whisper model " + name + ". Installed models: " +
    join(models_in(installed));
  if (!search.cache_dir.empty()) {
    error += "; downloaded, in " + search.cache_dir + ": " + join(models_in(search.cache_dir));
  }
  if (!catalog) {
    error += ". " + catalog_error;
  } else if (!entry) {
    error += ". Models that can be downloaded are listed in " +
      (*share / "models.txt").string() + "; or give the path of a model file";
  } else {
    error += ". " + name + " can be downloaded, but downloads are off (whisper.download)";
  }
  return std::nullopt;
}

}  // namespace audio2_whisper_stt
