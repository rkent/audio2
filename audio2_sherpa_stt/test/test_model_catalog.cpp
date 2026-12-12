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

// The model catalog, and finding and downloading models. Downloads come from a local HTTP
// server, as Hugging Face would serve them (a redirect to the file), so the tests need no
// network.

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#include <direct.h>
#include <io.h>
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif
#include <gtest/gtest.h>
#include <openssl/evp.h>
#include <stdlib.h>

#include <atomic>
#include <cstring>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "ModelCatalog.hpp"

using audio2_sherpa_stt::check_model;
using audio2_sherpa_stt::find_model;
using audio2_sherpa_stt::ModelCatalog;
using audio2_sherpa_stt::ModelInfo;
using audio2_sherpa_stt::ModelSearch;
namespace fs = std::filesystem;

namespace
{

#ifdef _WIN32
using Socket = SOCKET;
constexpr Socket NO_SOCKET = INVALID_SOCKET;
#define MSG_NOSIGNAL 0
int close_socket(Socket socket) {return ::closesocket(socket);}
// Winsock must be started before sockets are made
const int winsock_started = [] {
    WSADATA data;
    return WSAStartup(MAKEWORD(2, 2), &data);
  }();
// Windows has no mkdtemp: fill in the XXXXXX of pattern, then make the folder
char * mkdtemp(char * pattern)
{
  if (_mktemp_s(pattern, std::strlen(pattern) + 1) != 0 || _mkdir(pattern) != 0) {
    return nullptr;
  }
  return pattern;
}
#else
using Socket = int;
constexpr Socket NO_SOCKET = -1;
int close_socket(Socket socket) {return ::close(socket);}
#endif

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

void write_file(const fs::path & path, const std::string & data)
{
  fs::create_directories(path.parent_path());
  std::ofstream(path, std::ios::binary) << data;
}

// An HTTP server on 127.0.0.1, answering one request per connection. The handler is given the
// method and path, and returns the whole reply.
class HttpServer
{
public:
  using Handler = std::function<std::string(const std::string & method, const std::string & path)>;

  explicit HttpServer(Handler handler)
  : handler_(std::move(handler))
  {
    fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    address.sin_port = 0;
    socklen_t length = sizeof(address);
    if (fd_ == NO_SOCKET || ::bind(fd_, reinterpret_cast<sockaddr *>(&address),
        sizeof(address)) != 0 ||
      ::listen(fd_, 8) != 0 ||
      ::getsockname(fd_, reinterpret_cast<sockaddr *>(&address), &length) != 0)
    {
      throw std::runtime_error("cannot start the test HTTP server");
    }
    port_ = ntohs(address.sin_port);
    thread_ = std::thread([this] {serve();});
  }

  ~HttpServer()
  {
    // Wake the accept() of serve() with a connection of our own. Shutting the listening socket
    // down does this on Linux, but not on macOS.
    stopping_ = true;
    const Socket waker = ::socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    address.sin_port = htons(static_cast<uint16_t>(port_));
    if (waker != NO_SOCKET) {
      ::connect(waker, reinterpret_cast<sockaddr *>(&address), sizeof(address));
      close_socket(waker);
    }
    thread_.join();
    close_socket(fd_);
  }

  std::string url() const {return "http://127.0.0.1:" + std::to_string(port_);}

  // The requests so far, as "METHOD PATH"
  std::vector<std::string> requests()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return requests_;
  }

private:
  void serve()
  {
    while (true) {
      const Socket client = ::accept(fd_, nullptr, nullptr);
      if (client == NO_SOCKET) {
        return;
      }
      if (stopping_) {
        close_socket(client);
        return;
      }
      std::string request;
      char buffer[4096];
      while (request.find("\r\n\r\n") == std::string::npos) {
        const auto got = ::recv(client, buffer, sizeof(buffer), 0);
        if (got <= 0) {
          break;
        }
        request.append(buffer, static_cast<size_t>(got));
      }
      const auto space = request.find(' ');
      const auto end = request.find(' ', space + 1);
      const std::string method = request.substr(0, space);
      const std::string path = request.substr(space + 1, end - space - 1);
      {
        std::lock_guard<std::mutex> lock(mutex_);
        requests_.push_back(method + " " + path);
      }
      const std::string reply = handler_(method, path);
      for (size_t sent = 0; sent < reply.size(); ) {
        const auto n = ::send(client, reply.data() + sent, reply.size() - sent, MSG_NOSIGNAL);
        if (n <= 0) {
          break;
        }
        sent += static_cast<size_t>(n);
      }
      close_socket(client);
    }
  }

  Handler handler_;
  Socket fd_ = NO_SOCKET;
  int port_ = 0;
  std::atomic<bool> stopping_{false};
  std::thread thread_;
  std::mutex mutex_;
  std::vector<std::string> requests_;
};

std::string reply(
  const std::string & method, const std::string & status, const std::string & headers,
  const std::string & body = "")
{
  return "HTTP/1.1 " + status + "\r\n" + headers + "Content-Length: " +
         std::to_string(body.size()) + "\r\nConnection: close\r\n\r\n" +
         (method == "HEAD" ? "" : body);
}

// The text of a catalog with one model of two files at url, with these hashes and sizes
std::string catalog_text(
  const std::string & url, const std::string & encoder_sha, std::size_t encoder_size,
  const std::string & tokens_sha, std::size_t tokens_size)
{
  return "# A test catalog\n"
         "model test-model offline-sense-voice\n"
         "  about A test model\n"
         "  url " + url + "\n"
         "  file model model.onnx " + encoder_sha + " " + std::to_string(encoder_size) + "\n"
         "  file tokens tokens.txt " + tokens_sha + " " + std::to_string(tokens_size) + "\n"
         "  language en de\n"
         "  license MIT\n";
}

// A server with a model's files, and folders to install and download them into
class ModelCatalogTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    std::string pattern = (fs::temp_directory_path() / "test_model_catalog_XXXXXX").string();
    ASSERT_NE(mkdtemp(pattern.data()), nullptr);
    root_ = pattern;
    // Large enough to arrive in several pieces
    model_.assign(300000, 'w');
    for (std::size_t i = 0; i < model_.size(); i += 97) {
      model_[i] = static_cast<char>('a' + i % 26);
    }
    tokens_ = "a 0\nb 1\n";
    server_ = std::make_unique<HttpServer>(
      [this](const std::string & method, const std::string & path) {
        if (path == "/repo/resolve/rev/model.onnx") {
          return reply(method, "302 Found", "Location: /cdn/model\r\n");
        } else if (path == "/cdn/model") {
          return reply(method, "200 OK", "", model_);
        } else if (path == "/repo/resolve/rev/tokens.txt") {
          return reply(method, "200 OK", "", tokens_);
        } else if (path.rfind("/tts/", 0) == 0) {
          return reply(method, "200 OK", "", tokens_);
        } else if (path == "/voices/v.wav") {
          return reply(method, "200 OK", "", model_);
        }
        return reply(method, "404 Not Found", "");
      });
    std::string error;
    auto catalog = ModelCatalog::parse(
      catalog_text(server_->url() + "/repo/resolve/rev", sha256(model_), model_.size(),
      sha256(tokens_), tokens_.size()), "", error);
    ASSERT_TRUE(catalog.has_value()) << error;
    model_info_ = catalog->models.at(0);
    search_.cache_dir = (root_ / "cache").string();
    search_.installed_dir = (root_ / "installed").string();
    search_.download = true;
  }

  void TearDown() override
  {
    server_.reset();
    std::error_code ec;
    fs::remove_all(root_, ec);
  }

  fs::path root_;
  std::string model_;
  std::string tokens_;
  std::unique_ptr<HttpServer> server_;
  ModelInfo model_info_;
  ModelSearch search_;
};

}  // namespace

TEST(ModelCatalogParse, Installed)
{
  std::string error;
  auto catalog = ModelCatalog::installed(error);
  ASSERT_TRUE(catalog.has_value()) << error;
  for (const char * name : {"moonshine-tiny-en", "moonshine-base-en", "moonshine-v1-tiny-en",
      "zipformer-en", "zipformer-en-20m", "parakeet-tdt-v2-en", "parakeet-tdt-v3", "silero-vad"})
  {
    const auto * model = catalog->find(name);
    ASSERT_NE(model, nullptr) << name;
    EXPECT_FALSE(model->url.empty()) << name;
    EXPECT_GT(model->size(), 0u) << name;
    EXPECT_FALSE(model->license.empty()) << name;
  }
  EXPECT_TRUE(catalog->find("zipformer-en")->streaming());
  EXPECT_FALSE(catalog->find("moonshine-tiny-en")->streaming());
  EXPECT_TRUE(catalog->find("silero-vad")->is_vad());
  EXPECT_EQ(catalog->find("moonshine-tiny-en")->languages, std::vector<std::string>{"en"});
  // The Zipformers' vocabulary, for hotwords, is installed with the catalog
  for (const char * name : {"zipformer-en", "zipformer-en-20m"}) {
    const std::string & vocab = catalog->find(name)->bpe_vocab;
    EXPECT_TRUE(fs::is_regular_file(vocab)) << name << ": " << vocab;
  }
  EXPECT_TRUE(catalog->find("moonshine-tiny-en")->bpe_vocab.empty());
  EXPECT_EQ(catalog->names().find("silero-vad"), std::string::npos) << catalog->names();
  // The default is the first model sherpa_onnx_vendor installed, if it installed any
  const std::string default_model = audio2_sherpa_stt::default_model();
  ASSERT_NE(catalog->find(default_model), nullptr) << default_model;
  EXPECT_FALSE(catalog->find(default_model)->is_tts()) << default_model;

  // Speech synthesis, with its voices, each downloaded from a URL of its own
  const auto * tts = catalog->find(audio2_sherpa_stt::DEFAULT_TTS_MODEL);
  ASSERT_NE(tts, nullptr);
  EXPECT_TRUE(tts->is_tts());
  EXPECT_FALSE(tts->streaming());
  EXPECT_EQ(tts->voices(), (std::vector<std::string>{"alba", "marius", "javert"}));
  for (const auto & voice : tts->voices()) {
    const auto * file = tts->file("voice:" + voice);
    ASSERT_NE(file, nullptr) << voice;
    EXPECT_EQ(file->name, "voices/" + voice + ".wav");
    EXPECT_EQ(file->url.rfind("https://huggingface.co/kyutai/tts-voices/resolve/", 0), 0u)
      << file->url;
  }
  EXPECT_EQ(catalog->names().find("pocket-tts-en"), std::string::npos) << catalog->names();
  EXPECT_EQ(catalog->names(true), "pocket-tts-en");
}

TEST(ModelCatalogParse, Voices)
{
  const std::string sha(64, 'a');
  const std::string tts =
    "model t tts-pocket\n url https://x\n"
    " file lm_flow f " + sha + " 1\n file lm_main m " + sha + " 1\n"
    " file encoder e " + sha + " 1\n file decoder d " + sha + " 1\n"
    " file text_conditioner c " + sha + " 1\n file vocab_json v " + sha + " 1\n"
    " file token_scores_json s " + sha + " 1\n";
  std::string error;
  auto catalog = ModelCatalog::parse(
    tts + " voice b https://y/b.wav " + sha + " 2\n voice a mine/a.wav\n", "/base", error);
  ASSERT_TRUE(catalog.has_value()) << error;
  const auto & model = catalog->models.at(0);
  EXPECT_EQ(model.voices(), (std::vector<std::string>{"b", "a"}));
  EXPECT_EQ(model.file("voice:b")->url, "https://y/b.wav");
  EXPECT_EQ(model.file("voice:b")->name, "voices/b.wav");
  // A recording of your own, relative to the catalog
  EXPECT_EQ(model.file("voice:a")->name,
    fs::absolute(fs::path("/base") / "mine" / "a.wav").lexically_normal().string());
  EXPECT_TRUE(model.file("voice:a")->url.empty());

  auto fails = [&](const std::string & text, const std::string & why) {
      error.clear();
      EXPECT_FALSE(ModelCatalog::parse(text, "/base", error).has_value()) << text;
      EXPECT_NE(error.find(why), std::string::npos) << error;
    };
  fails(tts + " voice a x.wav\n voice a y.wav\n", "voice a is given twice");
  fails(tts + " voice a/b x.wav\n", "a voice name may have only");
  fails(tts + " voice a https://y/a.wav nothex 2\n", "expected voice NAME URL SHA256 SIZE");
  fails("model s offline-sense-voice\n dir d\n file model m\n file tokens t\n voice a x.wav\n",
    "only speech synthesis models have voices");
}

TEST(ModelCatalogParse, Errors)
{
  const std::string sha(64, 'a');
  std::string error;
  auto parse = [&](const std::string & text) {
      error.clear();
      return ModelCatalog::parse(text, "/base", error);
    };
  EXPECT_FALSE(parse("url https://x\n").has_value());
  EXPECT_NE(error.find("expected a model line first"), std::string::npos) << error;
  EXPECT_FALSE(parse("model a\n").has_value());
  EXPECT_NE(error.find("expected model NAME KIND"), std::string::npos) << error;
  EXPECT_FALSE(parse("model a offline-unknown\n dir x\n file model m.onnx\n").has_value());
  EXPECT_NE(error.find("unknown kind offline-unknown"), std::string::npos) << error;
  EXPECT_FALSE(parse("model a online-transducer\n dir x\n file encoder e.onnx\n"
    " file tokens t.txt\n").has_value());
  EXPECT_NE(error.find("needs the files decoder encoder joiner tokens, not encoder tokens"),
    std::string::npos) << error;
  EXPECT_FALSE(parse("model a vad-silero\n url https://x\n file model m.onnx\n").has_value());
  EXPECT_NE(error.find("needs its SHA256 and size"), std::string::npos) << error;
  EXPECT_FALSE(parse("model a vad-silero\n file model m.onnx\n").has_value());
  EXPECT_NE(error.find("give either a url or a dir"), std::string::npos) << error;
  EXPECT_FALSE(parse("model a vad-silero\n dir x\n file model m.onnx\n"
    "model a vad-silero\n dir y\n file model m.onnx\n").has_value());
  EXPECT_NE(error.find("is given twice"), std::string::npos) << error;
  EXPECT_FALSE(parse("model a vad-silero\n dir x\n file model ../m.onnx\n").has_value());
  EXPECT_NE(error.find("in the model's folder"), std::string::npos) << error;
  EXPECT_FALSE(parse("model a vad-silero\n dir x\n file model m.onnx 1234 5\n").has_value());
  EXPECT_NE(error.find("expected file ROLE FILE SHA256 SIZE"), std::string::npos) << error;
  EXPECT_FALSE(parse("model a vad-silero\n dir x\n file model m.onnx\n colour red\n")
    .has_value());
  EXPECT_NE(error.find("line 4 of the model catalog: not understood"), std::string::npos)
    << error;

  // Both versions of Moonshine
  auto v1 = parse("model m1 offline-moonshine\n url https://x\n"
      " file preprocessor p.onnx " + sha + " 1\n file encoder e.onnx " + sha + " 1\n"
      " file uncached_decoder u.onnx " + sha + " 1\n file cached_decoder c.onnx " + sha +
      " 1\n file tokens t.txt " + sha + " 1\n");
  EXPECT_TRUE(v1.has_value()) << error;
  auto v2 = parse("model m2 offline-moonshine\n dir m2\n file encoder e.ort\n"
      " file merged_decoder d.ort\n file tokens t.txt\ndefault m2\n");
  ASSERT_TRUE(v2.has_value()) << error;
  // Compared as paths, since Windows separates with backslashes
  EXPECT_EQ(fs::path(v2->models.at(0).dir), fs::path("/base/m2"));
  EXPECT_EQ(v2->default_model, "m2");
  EXPECT_FALSE(parse("model m3 offline-moonshine\n dir m3\n file encoder e.ort\n"
    " file tokens t.txt\n").has_value());
  EXPECT_NE(error.find("needs the files"), std::string::npos) << error;

  // A vocabulary for hotwords, relative to the catalog's folder unless absolute
  auto vocab = parse("model z online-transducer\n dir z\n file encoder e.onnx\n"
      " file decoder d.onnx\n file joiner j.onnx\n file tokens t.txt\n bpe_vocab v/bpe.vocab\n"
      "model y online-transducer\n dir y\n file encoder e.onnx\n file decoder d.onnx\n"
      " file joiner j.onnx\n file tokens t.txt\n bpe_vocab /abs/bpe.vocab\n");
  ASSERT_TRUE(vocab.has_value()) << error;
  EXPECT_EQ(fs::path(vocab->find("z")->bpe_vocab), fs::path("/base/v/bpe.vocab"));
  EXPECT_EQ(fs::path(vocab->find("y")->bpe_vocab), fs::path("/abs/bpe.vocab"));
  EXPECT_FALSE(parse("model z vad-silero\n dir z\n file model m.onnx\n bpe_vocab\n")
    .has_value());
  EXPECT_NE(error.find("not understood"), std::string::npos) << error;
}

TEST(ModelCatalogParse, Merge)
{
  std::string error;
  auto first = ModelCatalog::parse("model a vad-silero\n dir x\n file model m.onnx\n"
      "model b vad-silero\n dir x\n file model m.onnx\n", "", error);
  auto second = ModelCatalog::parse("model b vad-silero\n dir y\n file model m.onnx\n"
      "model c vad-silero\n dir y\n file model m.onnx\ndefault c\n", "", error);
  ASSERT_TRUE(first && second) << error;
  first->merge(*second);
  ASSERT_EQ(first->models.size(), 3u);
  EXPECT_EQ(first->find("b")->dir, "y");
  EXPECT_EQ(first->default_model, "c");
}

TEST_F(ModelCatalogTest, DownloadsOnceAndChecks)
{
  std::string error;
  auto paths = find_model(model_info_, search_, error);
  ASSERT_TRUE(paths.has_value()) << error;
  const fs::path folder = root_ / "cache" / "test-model";
  EXPECT_EQ(paths->at("model"), (folder / "model.onnx").string());
  EXPECT_EQ(paths->at("tokens"), (folder / "tokens.txt").string());
  EXPECT_EQ(fs::file_size(folder / "model.onnx"), model_.size());
  const auto requests = server_->requests().size();

  // Found in the cache, without asking the server again
  paths = find_model(model_info_, search_, error);
  ASSERT_TRUE(paths.has_value()) << error;
  EXPECT_EQ(server_->requests().size(), requests);

  // A file of the wrong size is downloaded again
  write_file(folder / "tokens.txt", "x");
  paths = find_model(model_info_, search_, error);
  ASSERT_TRUE(paths.has_value()) << error;
  EXPECT_EQ(fs::file_size(folder / "tokens.txt"), tokens_.size());
  EXPECT_EQ(server_->requests().size(), requests + 1);
}

TEST_F(ModelCatalogTest, InstalledFirst)
{
  write_file(root_ / "installed" / "test-model" / "model.onnx", model_);
  write_file(root_ / "installed" / "test-model" / "tokens.txt", tokens_);
  std::string error;
  auto paths = find_model(model_info_, search_, error);
  ASSERT_TRUE(paths.has_value()) << error;
  EXPECT_EQ(paths->at("model"), (root_ / "installed" / "test-model" / "model.onnx").string());
  EXPECT_TRUE(server_->requests().empty());
}

TEST_F(ModelCatalogTest, WrongHashLeavesNothing)
{
  model_info_.files.at(0).sha256 = std::string(64, '0');
  std::string error;
  EXPECT_FALSE(find_model(model_info_, search_, error).has_value());
  EXPECT_NE(error.find("its SHA256 is " + sha256(model_)), std::string::npos) << error;
  EXPECT_FALSE(fs::exists(root_ / "cache" / "test-model" / "model.onnx"));
  for (const auto & entry : fs::directory_iterator(root_ / "cache" / "test-model")) {
    EXPECT_EQ(entry.path().string().find(".part"), std::string::npos) << entry.path();
  }
}

TEST_F(ModelCatalogTest, WrongSizeOrMissing)
{
  std::string error;
  model_info_.files.at(1).size = tokens_.size() + 1;
  EXPECT_FALSE(find_model(model_info_, search_, error).has_value());
  EXPECT_NE(error.find("received"), std::string::npos) << error;

  model_info_.files.at(1).size = tokens_.size();
  model_info_.url = server_->url() + "/elsewhere";
  EXPECT_FALSE(find_model(model_info_, search_, error).has_value());
  EXPECT_NE(error.find("404"), std::string::npos) << error;
}

TEST_F(ModelCatalogTest, DownloadsOff)
{
  search_.download = false;
  std::string error;
  EXPECT_FALSE(find_model(model_info_, search_, error).has_value());
  EXPECT_NE(error.find("download_models test-model"), std::string::npos) << error;
  EXPECT_TRUE(server_->requests().empty());
}

TEST_F(ModelCatalogTest, Abort)
{
  search_.abort = [](std::uint64_t) {return true;};
  std::string error;
  EXPECT_FALSE(find_model(model_info_, search_, error).has_value());
  EXPECT_NE(error.find("interrupted"), std::string::npos) << error;
}

TEST_F(ModelCatalogTest, DownloadsVoices)
{
  const std::string sha_tokens = sha256(tokens_);
  const std::string size = std::to_string(tokens_.size());
  std::string text = "model tts-model tts-pocket\n url " + server_->url() + "/tts\n";
  for (const char * role : {"lm_flow", "lm_main", "encoder", "decoder", "text_conditioner",
      "vocab_json", "token_scores_json"})
  {
    text += " file " + std::string(role) + " " + role + ".onnx " + sha_tokens + " " + size +
      "\n";
  }
  text += " voice v " + server_->url() + "/voices/v.wav " + sha256(model_) + " " +
    std::to_string(model_.size()) + "\n";
  std::string error;
  auto catalog = ModelCatalog::parse(text, "", error);
  ASSERT_TRUE(catalog.has_value()) << error;
  auto paths = find_model(catalog->models.at(0), search_, error);
  ASSERT_TRUE(paths.has_value()) << error;
  const fs::path voice = root_ / "cache" / "tts-model" / "voices" / "v.wav";
  EXPECT_EQ(paths->at("voice:v"), voice.string());
  EXPECT_EQ(fs::file_size(voice), model_.size());
  EXPECT_EQ(paths->at("lm_flow"), (root_ / "cache" / "tts-model" / "lm_flow.onnx").string());
}

TEST_F(ModelCatalogTest, ModelInDir)
{
  std::string error;
  write_file(root_ / "mine" / "model.onnx", "m");
  const std::string text = "model mine offline-sense-voice\n dir mine\n file model model.onnx\n"
    " file tokens tokens.txt\n";
  auto catalog = ModelCatalog::parse(text, root_.string(), error);
  ASSERT_TRUE(catalog.has_value()) << error;
  EXPECT_FALSE(find_model(catalog->models.at(0), search_, error).has_value());
  EXPECT_NE(error.find("tokens.txt does not exist"), std::string::npos) << error;
  write_file(root_ / "mine" / "tokens.txt", "t");
  auto paths = find_model(catalog->models.at(0), search_, error);
  ASSERT_TRUE(paths.has_value()) << error;
  EXPECT_EQ(paths->at("tokens"), (root_ / "mine" / "tokens.txt").string());
  EXPECT_TRUE(server_->requests().empty());
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
