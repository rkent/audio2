// The list of models, finding models, and downloading them. Downloads come from file: URLs, so
// the tests need no network.

#include <gtest/gtest.h>
#include <openssl/evp.h>
#include <stdlib.h>

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "ModelStore.hpp"

using audio2_whisper_stt::download_model;
using audio2_whisper_stt::find_model;
using audio2_whisper_stt::ModelCatalog;
using audio2_whisper_stt::ModelEntry;
using audio2_whisper_stt::ModelSearch;
namespace fs = std::filesystem;

namespace
{

std::string sha256(const std::string & data)
{
  unsigned char hash[EVP_MAX_MD_SIZE];
  unsigned int length = 0;
  EVP_Digest(data.data(), data.size(), hash, &length, EVP_sha256(), nullptr);
  static const char digits[] = "0123456789abcdef";
  std::string text;
  for (unsigned int i = 0; i < length; ++i) {
    text += digits[hash[i] >> 4];
    text += digits[hash[i] & 0xf];
  }
  return text;
}

std::vector<std::string> files_in(const fs::path & folder)
{
  std::vector<std::string> names;
  std::error_code ec;
  for (const auto & entry : fs::directory_iterator(folder, ec)) {
    names.push_back(entry.path().filename().string());
  }
  return names;
}

// A model file to download, in a folder of its own, and a cache folder to download it into
class ModelStoreTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    std::string pattern = (fs::temp_directory_path() / "test_model_store_XXXXXX").string();
    ASSERT_NE(mkdtemp(pattern.data()), nullptr);
    root_ = pattern;
    source_ = root_ / "source";
    cache_ = root_ / "cache";
    fs::create_directories(source_);
    // Large enough to arrive in several pieces
    data_.assign(300000, 'w');
    for (std::size_t i = 0; i < data_.size(); i += 97) {
      data_[i] = static_cast<char>('a' + i % 26);
    }
    std::ofstream(source_ / "ggml-test-model.bin", std::ios::binary) << data_;
    model_.name = "test-model";
    model_.url = "file://" + (source_ / "ggml-test-model.bin").string();
    model_.sha256 = sha256(data_);
    model_.size = data_.size();
  }

  void TearDown() override
  {
    std::error_code ec;
    fs::remove_all(root_, ec);
  }

  fs::path root_;
  fs::path source_;
  fs::path cache_;
  std::string data_;
  ModelEntry model_;
};

}  // namespace

TEST(ModelCatalog, Parses)
{
  const std::string hash_a(64, 'a');
  const std::string hash_b(64, 'b');
  std::string error;
  auto catalog = ModelCatalog::parse(
    "# A comment\n"
    "\n"
    "url https://example.com/one\n"
    "first " + hash_a + " 100\n"
    "url https://example.com/two\n"
    "  second\t" + hash_b + "   2000  \n", error);
  ASSERT_TRUE(catalog.has_value()) << error;
  ASSERT_EQ(catalog->entries().size(), 2u);
  const ModelEntry * first = catalog->find("first");
  ASSERT_NE(first, nullptr);
  EXPECT_EQ(first->url, "https://example.com/one/ggml-first.bin");
  EXPECT_EQ(first->sha256, hash_a);
  EXPECT_EQ(first->size, 100u);
  const ModelEntry * second = catalog->find("second");
  ASSERT_NE(second, nullptr);
  EXPECT_EQ(second->url, "https://example.com/two/ggml-second.bin");
  EXPECT_EQ(second->size, 2000u);
  EXPECT_EQ(catalog->find("third"), nullptr);
}

TEST(ModelCatalog, RejectsMalformedLines)
{
  const std::string hash(64, 'a');
  const std::string url = "url https://example.com\n";
  const std::vector<std::string> texts = {
    "name " + hash + " 100\n",                    // No url line before it
    url + "name " + hash + "\n",                  // No size
    url + "name abc 100\n",                       // Short hash
    url + "name " + hash + " 10x\n",              // Size not a number
    url + "name " + hash + " 0\n",                // Empty
    url + "name " + std::string(64, 'G') + " 100\n",  // Not a hexadecimal hash
  };
  for (const std::string & text : texts) {
    std::string error;
    EXPECT_FALSE(ModelCatalog::parse(text, error).has_value()) << text;
    EXPECT_NE(error.find("malformed line"), std::string::npos) << error;
  }
}

TEST(ModelCatalog, InstalledListHasTheInstalledModels)
{
  std::string error;
  auto catalog = ModelCatalog::installed(error);
  ASSERT_TRUE(catalog.has_value()) << error;
  const ModelEntry * base = catalog->find("base.en");
  ASSERT_NE(base, nullptr);
  EXPECT_EQ(base->sha256, "a03779c86df3323075f5e796cb2ce5029f00ec8869eee3fdfb897afe36c6d002");
  EXPECT_EQ(base->size, 147964211u);
  EXPECT_EQ(base->url.rfind("https://huggingface.co/ggerganov/whisper.cpp/resolve/", 0), 0u);
  ASSERT_NE(catalog->find("silero-v6.2.0"), nullptr);
  EXPECT_NE(catalog->find("large-v3-turbo"), nullptr);
}

TEST_F(ModelStoreTest, Downloads)
{
  std::string error;
  auto path = download_model(model_, cache_.string(), {}, error);
  ASSERT_TRUE(path.has_value()) << error;
  EXPECT_EQ(fs::path(*path), cache_ / "ggml-test-model.bin");
  std::ifstream in(*path, std::ios::binary);
  std::string got((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  EXPECT_EQ(got, data_);
  // No temporary file is left
  EXPECT_EQ(files_in(cache_), std::vector<std::string>{"ggml-test-model.bin"});
}

TEST_F(ModelStoreTest, RejectsWrongHash)
{
  model_.sha256 = std::string(64, '0');
  std::string error;
  EXPECT_FALSE(download_model(model_, cache_.string(), {}, error).has_value());
  EXPECT_NE(error.find("SHA256"), std::string::npos) << error;
  EXPECT_TRUE(files_in(cache_).empty());
}

TEST_F(ModelStoreTest, RejectsWrongSize)
{
  std::string error;
  model_.size = data_.size() + 1;
  EXPECT_FALSE(download_model(model_, cache_.string(), {}, error).has_value());
  EXPECT_NE(error.find("received"), std::string::npos) << error;
  model_.size = data_.size() - 1;
  EXPECT_FALSE(download_model(model_, cache_.string(), {}, error).has_value());
  EXPECT_NE(error.find("larger than"), std::string::npos) << error;
  EXPECT_TRUE(files_in(cache_).empty());
}

TEST_F(ModelStoreTest, ReportsMissingFile)
{
  model_.url = "file://" + (source_ / "ggml-missing.bin").string();
  std::string error;
  EXPECT_FALSE(download_model(model_, cache_.string(), {}, error).has_value());
  EXPECT_NE(error.find("cannot download whisper model test-model"), std::string::npos) << error;
  EXPECT_TRUE(files_in(cache_).empty());
}

TEST_F(ModelStoreTest, StopsWhenAborted)
{
  int calls = 0;
  std::string error;
  EXPECT_FALSE(download_model(model_, cache_.string(),
    [&calls](std::uint64_t) {return ++calls > 0;}, error).has_value());
  EXPECT_GT(calls, 0);
  EXPECT_NE(error.find("interrupted"), std::string::npos) << error;
  EXPECT_TRUE(files_in(cache_).empty());
}

TEST_F(ModelStoreTest, FindsDownloadsAndRefuses)
{
  std::string error;
  auto catalog = ModelCatalog::parse(
    "url file://" + source_.string() + "\n"
    "test-model " + model_.sha256 + " " + std::to_string(model_.size) + "\n", error);
  ASSERT_TRUE(catalog.has_value()) << error;
  ModelSearch search;
  search.cache_dir = cache_.string();
  search.catalog = &*catalog;

  // Not downloaded while downloads are off
  EXPECT_FALSE(find_model("test-model", search, error).has_value());
  EXPECT_NE(error.find("downloads are off"), std::string::npos) << error;
  EXPECT_TRUE(files_in(cache_).empty());

  // Downloaded once
  search.download = true;
  auto path = find_model("test-model", search, error);
  ASSERT_TRUE(path.has_value()) << error;
  EXPECT_EQ(fs::path(*path), cache_ / "ggml-test-model.bin");

  // Then found in the cache, even with downloads off
  search.download = false;
  path = find_model("test-model", search, error);
  ASSERT_TRUE(path.has_value()) << error;
  EXPECT_EQ(fs::path(*path), cache_ / "ggml-test-model.bin");

  // A model in no list
  search.download = true;
  EXPECT_FALSE(find_model("no-such-model", search, error).has_value());
  EXPECT_NE(error.find("there is no whisper model no-such-model"), std::string::npos) << error;
  EXPECT_NE(error.find("downloaded, in " + cache_.string() + ": test-model"),
    std::string::npos) << error;
  EXPECT_NE(error.find("models.txt"), std::string::npos) << error;
}

TEST_F(ModelStoreTest, PrefersInstalledModels)
{
  // An installed model is used rather than downloaded, whatever the cache holds
  ModelSearch search;
  search.cache_dir = cache_.string();
  search.download = true;
  std::string error;
  auto path = find_model("base.en", search, error);
  ASSERT_TRUE(path.has_value()) << error;
  EXPECT_EQ(fs::path(*path).parent_path().filename(), "models");
  EXPECT_TRUE(files_in(cache_).empty());
}
