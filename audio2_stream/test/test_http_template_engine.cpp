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

// Tests of the HTTP template text-to-speech engine and its helpers

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <boost/asio.hpp>

#include "audio2_stream/TtsEngineRegistry.hpp"
#include "HttpTemplateEngine.hpp"

using audio2_stream::HttpLimits;
using audio2_stream::HttpTemplateEngine;
using audio2_stream::TtsAudioFormat;
using audio2_stream::TtsEngineRegistry;
using audio2_stream::TtsParams;
using audio2_stream::TtsSampleFormat;

namespace
{

void put16(std::vector<uint8_t> & out, uint16_t value)
{
  out.push_back(value & 0xff);
  out.push_back(value >> 8);
}

void put32(std::vector<uint8_t> & out, uint32_t value)
{
  for (int i = 0; i < 4; i++) {
    out.push_back((value >> (8 * i)) & 0xff);
  }
}

void put_id(std::vector<uint8_t> & out, const char * id)
{
  out.insert(out.end(), id, id + 4);
}

// A WAV file of the given 16-bit samples, with an odd-sized chunk before the audio (which must
// be skipped, with its padding byte)
std::vector<uint8_t> make_wav(const std::vector<int16_t> & samples, int samplerate, int channels)
{
  std::vector<uint8_t> wav;
  put_id(wav, "RIFF");
  put32(wav, 0);  // Size, unused
  put_id(wav, "WAVE");
  put_id(wav, "LIST");
  put32(wav, 3);
  wav.insert(wav.end(), {'a', 'b', 'c', 0});  // 3 bytes and a padding byte
  put_id(wav, "fmt ");
  put32(wav, 16);
  put16(wav, 1);  // PCM
  put16(wav, channels);
  put32(wav, samplerate);
  put32(wav, samplerate * channels * 2);
  put16(wav, channels * 2);
  put16(wav, 16);
  put_id(wav, "data");
  put32(wav, static_cast<uint32_t>(samples.size() * 2));
  for (int16_t sample : samples) {
    put16(wav, static_cast<uint16_t>(sample));
  }
  return wav;
}

std::vector<int16_t> ramp(std::size_t count)
{
  std::vector<int16_t> values(count);
  for (std::size_t i = 0; i < count; i++) {
    values[i] = static_cast<int16_t>(i * 13 - 5000);
  }
  return values;
}

// Collects what a parser or engine delivers
struct Collected
{
  std::optional<TtsAudioFormat> format;
  std::vector<uint8_t> bytes;
  std::size_t frames = 0;
  std::size_t frame_bytes = 0;

  audio2_stream::TtsEngine::FormatCallback on_format()
  {
    return [this](const TtsAudioFormat & f) {
             format = f;
             frame_bytes = f.channels * (f.sample_format == TtsSampleFormat::S16 ? 2 : 4);
             return true;
           };
  }

  audio2_stream::TtsEngine::AudioCallback on_audio()
  {
    return [this](const void * data, std::size_t count) {
             auto * p = static_cast<const uint8_t *>(data);
             bytes.insert(bytes.end(), p, p + count * frame_bytes);
             frames += count;
             return true;
           };
  }

  std::vector<int16_t> samples16() const
  {
    std::vector<int16_t> samples(bytes.size() / 2);
    std::memcpy(samples.data(), bytes.data(), samples.size() * 2);
    return samples;
  }
};

namespace asio = boost::asio;
using asio::ip::tcp;

std::string lower(std::string text)
{
  std::transform(text.begin(), text.end(), text.begin(), [](unsigned char c) {
      return static_cast<char>(std::tolower(c));
    });
  return text;
}

// An HTTP server on 127.0.0.1 that takes one connection, on its own thread. Once it has read
// the request (headers and body), it calls respond(socket, request, done); done is set when the
// server is destroyed, for responses that wait.
class FakeServer
{
public:
  using Respond =
    std::function<void (tcp::socket &, const std::string &, const std::atomic<bool> &)>;

  explicit FakeServer(Respond respond)
  : acceptor_(io_, tcp::endpoint(asio::ip::make_address("127.0.0.1"), 0)),
    respond_(std::move(respond))
  {
    port_ = acceptor_.local_endpoint().port();
    thread_ = std::thread([this] {run();});
  }

  ~FakeServer()
  {
    done_ = true;
    if (!accepted_) {
      // Unblock the accept, for a test that never connected
      try {
        tcp::socket socket(io_);
        socket.connect(tcp::endpoint(asio::ip::make_address("127.0.0.1"), port_));
      } catch (const std::exception &) {
      }
    }
    thread_.join();
  }

  unsigned short port() const {return port_;}

  std::string request()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return request_;
  }

private:
  void run()
  {
    try {
      tcp::socket socket(io_);
      acceptor_.accept(socket);
      accepted_ = true;
      if (done_) {
        return;
      }
      asio::streambuf buffer;
      asio::read_until(socket, buffer, "\r\n\r\n");
      std::string data(asio::buffers_begin(buffer.data()), asio::buffers_end(buffer.data()));
      std::size_t body_start = data.find("\r\n\r\n") + 4;
      std::string headers = lower(data.substr(0, body_start));
      std::size_t length = 0;
      auto at = headers.find("content-length:");
      if (at != std::string::npos) {
        length = std::stoul(headers.substr(at + 15));
      }
      if (data.size() < body_start + length) {
        std::string rest(body_start + length - data.size(), '\0');
        asio::read(socket, asio::buffer(rest));
        data += rest;
      }
      {
        std::lock_guard<std::mutex> lock(mutex_);
        request_ = data;
      }
      respond_(socket, data, done_);
    } catch (const std::exception &) {
      // The client went away
    }
  }

  asio::io_context io_;
  tcp::acceptor acceptor_;
  Respond respond_;
  unsigned short port_ = 0;
  std::atomic<bool> done_{false};
  std::atomic<bool> accepted_{false};
  std::mutex mutex_;
  std::string request_;
  std::thread thread_;
};

std::string http_response(int code, const std::string & body, const std::string & type)
{
  return "HTTP/1.1 " + std::to_string(code) + " X\r\nContent-Type: " + type +
         "\r\nContent-Length: " + std::to_string(body.size()) +
         "\r\nConnection: close\r\n\r\n" + body;
}

// Respond with a fixed reply
FakeServer::Respond reply_with(const std::string & response)
{
  return [response](tcp::socket & socket, const std::string &, const std::atomic<bool> &) {
           asio::write(socket, asio::buffer(response));
         };
}

// Never respond, until the server is destroyed
void stall(tcp::socket &, const std::string &, const std::atomic<bool> & done)
{
  while (!done) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
}

// A template for the server at port, with the given extra headers (as a JSON array)
std::filesystem::path write_template(unsigned short port, const std::string & headers)
{
  static int count = 0;
  auto path = std::filesystem::temp_directory_path() /
    ("audio2_http_template_test_" +
    std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + "_" +
    std::to_string(count++) + ".json");
  std::ofstream(path) << R"({"url": "http://127.0.0.1:)" << port << R"(/", "headers": )" <<
    headers << R"(, "body": {"text": "{{ text }}"}})";
  return path;
}

// Run one request to the server at port; return the error, if any
std::optional<std::string> speak(
  unsigned short port, Collected & got, const std::string & headers = "[]",
  HttpLimits limits = {}, const std::atomic<bool> * stop = nullptr)
{
  auto path = write_template(port, headers);
  HttpTemplateEngine engine(path, limits);
  TtsParams params;
  params.text = "Hello \"you\"";
  std::atomic<bool> never{false};
  auto error = engine.synthesize(params, got.on_format(), got.on_audio(), stop ? *stop : never);
  std::filesystem::remove(path);
  return error;
}

std::size_t count_of(const std::string & text, const std::string & part)
{
  std::size_t count = 0;
  for (auto at = text.find(part); at != std::string::npos; at = text.find(part, at + 1)) {
    count++;
  }
  return count;
}

double seconds_since(std::chrono::steady_clock::time_point start)
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}

}  // namespace

TEST(HttpTemplateEngine, SpeaksReply)
{
  auto wav = make_wav(ramp(100), 16000, 1);
  FakeServer server(reply_with(http_response(200, std::string(wav.begin(), wav.end()),
    "audio/wav")));
  Collected got;
  auto error = speak(server.port(), got, R"(["Authorization: Bearer key"])");
  EXPECT_EQ(error, std::nullopt) << *error;
  ASSERT_TRUE(got.format);
  EXPECT_EQ(got.format->samplerate, 16000);
  EXPECT_EQ(got.frames, 100u);
  auto request = server.request();
  EXPECT_NE(request.find("Authorization: Bearer key\r\n"), std::string::npos) << request;
  EXPECT_EQ(count_of(lower(request), "content-type:"), 1u) << request;
  EXPECT_NE(request.find("Content-Type: application/json\r\n"), std::string::npos) << request;
  // The text is escaped inside the JSON string. Kept out of the macro: MSVC's
  // traditional preprocessor mis-parses raw strings containing \" in macro arguments.
  const std::string expected_body = R"({"text":"Hello \"you\""})";
  EXPECT_NE(request.find(expected_body), std::string::npos) << request;
}

TEST(HttpTemplateEngine, TemplateContentTypeNotDuplicated)
{
  FakeServer server(reply_with(http_response(500, "", "text/plain")));
  Collected got;
  speak(server.port(), got, R"(["content-type: application/json; charset=utf-8"])");
  auto request = server.request();
  EXPECT_EQ(count_of(lower(request), "content-type:"), 1u) << request;
  EXPECT_NE(request.find("content-type: application/json; charset=utf-8\r\n"),
    std::string::npos) << request;
}

TEST(HttpTemplateEngine, ServerErrorMessageReported)
{
  FakeServer server(reply_with(http_response(400, R"({"error": "no voice 'Nobody'"})",
    "application/json")));
  Collected got;
  EXPECT_EQ(speak(server.port(), got), "HTTP error code: 400: no voice 'Nobody'");
  EXPECT_FALSE(got.format);
}

TEST(HttpTemplateEngine, StalledServerTimesOut)
{
  FakeServer server(stall);
  HttpLimits limits;
  limits.stall_timeout_s = 1;
  Collected got;
  auto start = std::chrono::steady_clock::now();
  auto error = speak(server.port(), got, "[]", limits);
  ASSERT_TRUE(error);
  EXPECT_NE(error->find("no data for 1 s"), std::string::npos) << *error;
  // curl measures the speed over the last few seconds, so it gives up after about 6 s however
  // short the limit; the point is that it gives up
  EXPECT_LT(seconds_since(start), 30.0);
}

TEST(HttpTemplateEngine, StopEndsWaitingRequest)
{
  FakeServer server(stall);
  std::atomic<bool> stop{false};
  std::thread stopper([&stop] {
      std::this_thread::sleep_for(std::chrono::milliseconds(200));
      stop = true;
    });
  Collected got;
  auto start = std::chrono::steady_clock::now();
  EXPECT_EQ(speak(server.port(), got, "[]", HttpLimits{}, &stop), std::nullopt);
  EXPECT_LT(seconds_since(start), 5.0) << "stopped well before the stall timeout";
  stopper.join();
}

TEST(HttpTemplateEngine, LargeReplyRejected)
{
  FakeServer server(reply_with(http_response(200, std::string(10000, 'x'), "audio/wav")));
  HttpLimits limits;
  limits.max_reply_bytes = 1000;
  Collected got;
  EXPECT_EQ(speak(server.port(), got, "[]", limits),
    "The reply is larger than the limit of 1000 bytes");
}

TEST(HttpTemplateEngine, HttpErrorMessage)
{
  using audio2_stream::http_error_message;
  auto text = [](const std::string & body) {return std::vector<uint8_t>(body.begin(), body.end());};
  EXPECT_EQ(http_error_message(500, {}), "HTTP error code: 500");
  // Ours, OpenAI's, ElevenLabs', FastAPI's and others
  EXPECT_EQ(http_error_message(400, text(R"({"error": "bad speed"})")),
    "HTTP error code: 400: bad speed");
  EXPECT_EQ(http_error_message(401, text(R"({"error": {"message": "Invalid key", "code": 1}})")),
    "HTTP error code: 401: Invalid key");
  EXPECT_EQ(http_error_message(400, text(R"({"detail": {"status": "x", "message": "No voice"}})")),
    "HTTP error code: 400: No voice");
  EXPECT_EQ(http_error_message(404, text(R"({"detail": "Not Found"})")),
    "HTTP error code: 404: Not Found");
  EXPECT_EQ(http_error_message(400, text(R"({"message": "Too long"})")),
    "HTTP error code: 400: Too long");
  EXPECT_EQ(http_error_message(400, text(R"({"code": 7})")), "HTTP error code: 400");
  // Plain text, made one line; binary data is left out; long messages are cut short
  EXPECT_EQ(http_error_message(500, text("Internal\nServer Error\n")),
    "HTTP error code: 500: Internal Server Error");
  EXPECT_EQ(http_error_message(500, {'a', 0, 'b'}), "HTTP error code: 500");
  auto message = http_error_message(500, text(std::string(1000, 'y')));
  EXPECT_EQ(message, "HTTP error code: 500: " + std::string(300, 'y') + "...");
}

TEST(HttpTemplateEngine, HasHeader)
{
  using audio2_stream::has_header;
  EXPECT_TRUE(has_header({"Accept: */*", "content-TYPE: text/plain"}, "Content-Type"));
  EXPECT_FALSE(has_header({"Accept: */*", "X-Content-Type: a"}, "Content-Type"));
  EXPECT_FALSE(has_header({}, "Content-Type"));
}

TEST(DecodeSoundFile, DecodesToFloat)
{
  auto wav = make_wav(ramp(2000), 24000, 2);
  Collected got;
  std::atomic<bool> stop{false};
  auto error = audio2_stream::decode_sound_file(wav, got.on_format(), got.on_audio(), stop);
  EXPECT_EQ(error, std::nullopt) << *error;
  ASSERT_TRUE(got.format);
  EXPECT_EQ(got.format->samplerate, 24000);
  EXPECT_EQ(got.format->channels, 2);
  EXPECT_EQ(got.format->sample_format, TtsSampleFormat::F32);
  EXPECT_EQ(got.frames, 1000u);
}

TEST(TtsEngineRegistry, TemplatesRegistered)
{
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  auto node = std::make_shared<rclcpp::Node>("http_template_engine_test");
  TtsEngineRegistry registry(*node);
  // No name means the default provider: the node does not declare tts_default_provider, so it is
  // flite if it was built, or else an installed worker, if any
  if (registry.find("flite")) {
    EXPECT_EQ(registry.default_provider(), "flite");
  }
  EXPECT_NE(registry.default_provider(), "voca-http");
  EXPECT_NE(registry.default_provider(), "tone");
  if (!registry.default_provider().empty()) {
    EXPECT_EQ(registry.find(""), registry.find(registry.default_provider()));
  } else {
    EXPECT_EQ(registry.find(""), nullptr);
  }
  EXPECT_NE(registry.find("voca-http"), nullptr) << "installed template";
  EXPECT_NE(registry.find("tone"), nullptr) << "plugins are still found";
  EXPECT_EQ(registry.find("no-such-provider"), nullptr);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
