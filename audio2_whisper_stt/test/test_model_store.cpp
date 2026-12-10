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

// Finding models, and downloading them. Downloads come from a local HTTP server that answers as
// Hugging Face does: a redirect carrying the file's SHA256 and size in X-Linked-Etag and
// X-Linked-Size, to the file itself. So the tests need no network.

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

#include "ModelStore.hpp"

using audio2_whisper_stt::download_model;
using audio2_whisper_stt::find_model;
using audio2_whisper_stt::look_up_model;
using audio2_whisper_stt::ModelEntry;
using audio2_whisper_stt::ModelSearch;
using audio2_whisper_stt::ModelSources;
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

std::vector<std::string> files_in(const fs::path & folder)
{
  std::vector<std::string> names;
  std::error_code ec;
  for (const auto & entry : fs::directory_iterator(folder, ec)) {
    names.push_back(entry.path().filename().string());
  }
  return names;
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

// A server with models in the layout of Hugging Face, and a cache folder to download them into
class ModelStoreTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    std::string pattern = (fs::temp_directory_path() / "test_model_store_XXXXXX").string();
    ASSERT_NE(mkdtemp(pattern.data()), nullptr);
    root_ = pattern;
    cache_ = root_ / "cache";
    // Large enough to arrive in several pieces
    data_.assign(300000, 'w');
    for (std::size_t i = 0; i < data_.size(); i += 97) {
      data_[i] = static_cast<char>('a' + i % 26);
    }
    sha256_ = sha256(data_);
    size_ = std::to_string(data_.size());
    server_ = std::make_unique<HttpServer>(
      [this](const std::string & method, const std::string & path) {
        const std::string linked = "X-Linked-Etag: \"" + sha256_ + "\"\r\nX-Linked-Size: " +
        size_ + "\r\n";
        if (path == "/models/ggml-test-model.bin" || path == "/vad/ggml-silero-test.bin") {
          return reply(method, "302 Found", "Location: /cdn/blob\r\n" + linked);
        } else if (path == "/models/ggml-unchecked.bin" || path == "/cdn/blob") {
          return reply(method, "200 OK", "", data_);
        }
        return reply(method, "404 Not Found", "X-Error-Code: EntryNotFound\r\n");
      });
    sources_.models = server_->url() + "/models";
    sources_.vad = server_->url() + "/vad";
    sources_.list = "https://example.com/models";
    search_.cache_dir = cache_.string();
    search_.download = true;
    search_.sources = &sources_;
  }

  void TearDown() override
  {
    server_.reset();
    std::error_code ec;
    fs::remove_all(root_, ec);
  }

  ModelEntry entry() const
  {
    ModelEntry model;
    model.name = "test-model";
    model.url = sources_.url_of("test-model");
    model.sha256 = sha256(data_);
    model.size = data_.size();
    return model;
  }

  fs::path root_;
  fs::path cache_;
  std::string data_;
  // What the server says the file's hash and size are
  std::string sha256_;
  std::string size_;
  std::unique_ptr<HttpServer> server_;
  ModelSources sources_;
  ModelSearch search_;
};

}  // namespace

TEST(ModelSources, Parses)
{
  std::string error;
  auto sources = ModelSources::parse(
    "# A comment\n"
    "\n"
    "models https://example.com/models\n"
    "  vad\thttps://example.com/vad  \n"
    "list https://example.com/list\n"
    "default small.en\n", error);
  ASSERT_TRUE(sources.has_value()) << error;
  EXPECT_EQ(sources->list, "https://example.com/list");
  EXPECT_EQ(sources->default_model, "small.en");
  EXPECT_EQ(sources->url_of("small.en"), "https://example.com/models/ggml-small.en.bin");
  EXPECT_EQ(sources->url_of("silero-v6.2.0"), "https://example.com/vad/ggml-silero-v6.2.0.bin");

  const std::vector<std::string> malformed = {
    "models https://example.com/models\n",  // No vad
    "models a\nvad b\nother c\n",           // Unknown key
    "models a b\nvad c\n",                  // Two values
  };
  for (const auto & text : malformed) {
    EXPECT_FALSE(ModelSources::parse(text, error).has_value()) << text;
  }
}

TEST(ModelSources, InstalledArePinnedRevisions)
{
  std::string error;
  auto sources = ModelSources::installed(error);
  ASSERT_TRUE(sources.has_value()) << error;
  EXPECT_EQ(sources->models.rfind("https://huggingface.co/ggerganov/whisper.cpp/resolve/", 0), 0u)
    << sources->models;
  EXPECT_EQ(sources->vad.rfind("https://huggingface.co/ggml-org/whisper-vad/resolve/", 0), 0u)
    << sources->vad;
  EXPECT_EQ(sources->list.rfind("https://huggingface.co/ggerganov/whisper.cpp/tree/", 0), 0u)
    << sources->list;
}

TEST_F(ModelStoreTest, LooksUpHashAndSize)
{
  std::string error;
  auto model = look_up_model("test-model", sources_, error);
  ASSERT_TRUE(model.has_value()) << error;
  EXPECT_EQ(model->url, server_->url() + "/models/ggml-test-model.bin");
  EXPECT_EQ(model->sha256, sha256(data_));
  EXPECT_EQ(model->size, data_.size());
  // From the redirect itself, which is not followed
  EXPECT_EQ(server_->requests(), std::vector<std::string>{"HEAD /models/ggml-test-model.bin"});
}

TEST_F(ModelStoreTest, LookUpReportsMissingModels)
{
  std::string error;
  EXPECT_FALSE(look_up_model("no-such-model", sources_, error).has_value());
  EXPECT_EQ(error, "there is no whisper model no-such-model to download. The models are listed "
    "at https://example.com/models");
}

TEST_F(ModelStoreTest, LookUpNeedsHashAndSize)
{
  std::string error;
  EXPECT_FALSE(look_up_model("unchecked", sources_, error).has_value());
  EXPECT_NE(error.find("did not give its SHA256 and size"), std::string::npos) << error;
  sha256_ = "not a hash";
  EXPECT_FALSE(look_up_model("test-model", sources_, error).has_value());
  EXPECT_NE(error.find("did not give its SHA256 and size"), std::string::npos) << error;
}

TEST_F(ModelStoreTest, DownloadsOnceThroughRedirect)
{
  std::string error;
  auto path = find_model("test-model", search_, error);
  ASSERT_TRUE(path.has_value()) << error;
  EXPECT_EQ(fs::path(*path), cache_ / "ggml-test-model.bin");
  std::ifstream in(*path, std::ios::binary);
  std::string got((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  EXPECT_EQ(got, data_);
  // No temporary file is left
  EXPECT_EQ(files_in(cache_), std::vector<std::string>{"ggml-test-model.bin"});
  EXPECT_EQ(server_->requests(), (std::vector<std::string>{
    "HEAD /models/ggml-test-model.bin", "GET /models/ggml-test-model.bin", "GET /cdn/blob"}));

  // Then found in the cache, without asking the server again
  path = find_model("test-model", search_, error);
  ASSERT_TRUE(path.has_value()) << error;
  EXPECT_EQ(fs::path(*path), cache_ / "ggml-test-model.bin");
  EXPECT_EQ(server_->requests().size(), 3u);
}

TEST_F(ModelStoreTest, VoiceActivityDetectorsComeFromTheirSource)
{
  std::string error;
  auto path = find_model("silero-test", search_, error);
  ASSERT_TRUE(path.has_value()) << error;
  EXPECT_EQ(server_->requests().front(), "HEAD /vad/ggml-silero-test.bin");
}

TEST_F(ModelStoreTest, RejectsWrongHash)
{
  sha256_ = std::string(64, '0');
  std::string error;
  EXPECT_FALSE(find_model("test-model", search_, error).has_value());
  EXPECT_NE(error.find("its SHA256 is " + sha256(data_)), std::string::npos) << error;
  EXPECT_TRUE(files_in(cache_).empty());
}

TEST_F(ModelStoreTest, RejectsWrongSize)
{
  std::string error;
  size_ = std::to_string(data_.size() + 1);
  EXPECT_FALSE(find_model("test-model", search_, error).has_value());
  EXPECT_NE(error.find("received"), std::string::npos) << error;
  size_ = std::to_string(data_.size() - 1);
  EXPECT_FALSE(find_model("test-model", search_, error).has_value());
  EXPECT_NE(error.find("larger than"), std::string::npos) << error;
  EXPECT_TRUE(files_in(cache_).empty());
}

TEST_F(ModelStoreTest, StopsWhenAborted)
{
  int calls = 0;
  std::string error;
  EXPECT_FALSE(download_model(entry(), cache_.string(),
    [&calls](std::uint64_t) {return ++calls > 0;}, error).has_value());
  EXPECT_GT(calls, 0);
  EXPECT_NE(error.find("interrupted"), std::string::npos) << error;
  EXPECT_TRUE(files_in(cache_).empty());
}

TEST_F(ModelStoreTest, DownloadsOnlyIfAllowed)
{
  search_.download = false;
  std::string error;
  EXPECT_FALSE(find_model("test-model", search_, error).has_value());
  EXPECT_NE(error.find("there is no whisper model test-model"), std::string::npos) << error;
  EXPECT_NE(error.find("downloaded, in " + cache_.string() + ": none"), std::string::npos)
    << error;
  EXPECT_NE(error.find("download_models test-model"), std::string::npos) << error;
  EXPECT_TRUE(server_->requests().empty());
}

TEST_F(ModelStoreTest, PrefersInstalledModels)
{
  std::string error;
  if (!find_model("base.en", ModelSearch{}, error)) {
    GTEST_SKIP() << "base.en is not installed with whisper_cpp_vendor";
  }
  auto path = find_model("base.en", search_, error);
  ASSERT_TRUE(path.has_value()) << error;
  EXPECT_EQ(fs::path(*path).parent_path().filename(), "models");
  EXPECT_TRUE(server_->requests().empty());
}
