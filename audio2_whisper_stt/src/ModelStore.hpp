#ifndef AUDIO2_WHISPER_STT__MODELSTORE_HPP_
#define AUDIO2_WHISPER_STT__MODELSTORE_HPP_

// Finding whisper.cpp models, and downloading them. Internal to audio2_whisper_stt.

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

namespace audio2_whisper_stt
{

// A model that can be downloaded: the file ggml-NAME.bin at url
struct ModelEntry
{
  std::string name;
  std::string url;
  std::string sha256;
  std::uint64_t size = 0;
};

// The models of a list in the format of whisper_cpp_vendor's models.txt: lines of "url URL",
// for the models after it, and "NAME SHA256 SIZE". Blank lines and lines starting with # are
// ignored.
class ModelCatalog
{
public:
  // Parse the text of a list; nullopt, with the reason in error, if it is malformed
  static std::optional<ModelCatalog> parse(const std::string & text, std::string & error);
  // Read and parse a file
  static std::optional<ModelCatalog> read(const std::string & path, std::string & error);
  // The list whisper_cpp_vendor installs
  static std::optional<ModelCatalog> installed(std::string & error);

  const ModelEntry * find(const std::string & name) const;
  const std::vector<ModelEntry> & entries() const {return entries_;}

private:
  std::vector<ModelEntry> entries_;
};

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
  // Download models in the catalog that are not in the installed models or cache_dir
  bool download = false;
  // The models that can be downloaded; nullptr for the installed list
  const ModelCatalog * catalog = nullptr;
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

#endif  // AUDIO2_WHISPER_STT__MODELSTORE_HPP_
