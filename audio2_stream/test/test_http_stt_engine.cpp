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

// Tests of the HTTP template speech-to-text engine, against a fake server, and of the energy
// voice activity detector

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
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

#include "audio2_stream/SttEngineRegistry.hpp"
#include "EnergyVoiceDetector.hpp"
#include "HttpSttEngine.hpp"
#include "whisper_languages.hpp"

using audio2_stream::EnergyVoiceDetector;
using audio2_stream::HttpSttEngine;
using audio2_stream::HttpSttSettings;
using audio2_stream::ReplyFormat;
using audio2_stream::Transcription;
using audio2_stream::SttEngineRegistry;
using audio2_stream::SttParams;
using audio2_stream::SttTranscript;

namespace
{

namespace asio = boost::asio;
using asio::ip::tcp;

constexpr int RATE = HttpSttEngine::SAMPLERATE;

std::string lower(std::string text)
{
  std::transform(text.begin(), text.end(), text.begin(), [](unsigned char c) {
      return static_cast<char>(std::tolower(c));
    });
  return text;
}

std::string http_response(int code, const std::string & body, const std::string & type)
{
  return "HTTP/1.1 " + std::to_string(code) + " X\r\nContent-Type: " + type +
         "\r\nContent-Length: " + std::to_string(body.size()) +
         "\r\nConnection: close\r\n\r\n" + body;
}

std::string json_reply(const std::string & text)
{
  return http_response(200, R"({"text": ")" + text + R"("})", "application/json");
}

// As json_reply, but leaving the connection open for the next request
std::string keep_alive_json_reply(const std::string & text)
{
  const std::string body = R"({"text": ")" + text + R"("})";
  return "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: " +
         std::to_string(body.size()) + "\r\n\r\n" + body;
}

// An HTTP server on 127.0.0.1, on its own thread, that answers each connection in turn with
// respond(index, request, done): the response to write, or "" to write nothing (once done is
// set, when the server is destroyed). It records the requests.
class FakeServer
{
public:
  using Respond =
    std::function<std::string (std::size_t, const std::string &, const std::atomic<bool> &)>;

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
    // Unblock the accept
    try {
      tcp::socket socket(io_);
      socket.connect(tcp::endpoint(asio::ip::make_address("127.0.0.1"), port_));
    } catch (const std::exception &) {
    }
    thread_.join();
  }

  unsigned short port() const {return port_;}

  // The connections accepted so far
  int connections() const {return connections_.load();}

  std::vector<std::string> requests()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return requests_;
  }

private:
  void run()
  {
    while (!done_) {
      try {
        tcp::socket socket(io_);
        acceptor_.accept(socket);
        if (done_) {
          return;
        }
        connections_++;
        // Answer requests on the connection until a response closes it, or the client does
        asio::streambuf buffer;
        bool keep_open = true;
        while (keep_open && !done_) {
          asio::read_until(socket, buffer, "\r\n\r\n");
          const std::string start(asio::buffers_begin(buffer.data()),
            asio::buffers_end(buffer.data()));
          const std::size_t body_start = start.find("\r\n\r\n") + 4;
          const std::string headers = lower(start.substr(0, body_start));
          std::size_t length = 0;
          const auto at = headers.find("content-length:");
          if (at != std::string::npos) {
            length = std::stoul(headers.substr(at + 15));
          }
          const std::size_t total = body_start + length;
          if (buffer.size() < total) {
            asio::read(socket, buffer, asio::transfer_exactly(total - buffer.size()));
          }
          const std::string data(asio::buffers_begin(buffer.data()),
            asio::buffers_begin(buffer.data()) + total);
          buffer.consume(total);
          std::size_t index = 0;
          {
            std::lock_guard<std::mutex> lock(mutex_);
            index = requests_.size();
            requests_.push_back(data);
          }
          const std::string response = respond_(index, data, done_);
          if (!response.empty()) {
            asio::write(socket, asio::buffer(response));
          }
          keep_open = !response.empty() &&
            lower(response).find("connection: close") == std::string::npos;
        }
      } catch (const std::exception &) {
        // The client went away
      }
    }
  }

  asio::io_context io_;
  tcp::acceptor acceptor_;
  Respond respond_;
  unsigned short port_ = 0;
  std::atomic<bool> done_{false};
  std::atomic<int> connections_{0};
  std::mutex mutex_;
  std::vector<std::string> requests_;
  std::thread thread_;
};

// Reply to every request with response
FakeServer::Respond always(const std::string & response)
{
  return [response](std::size_t, const std::string &, const std::atomic<bool> &) {
           return response;
         };
}

// A template file with the given text; removed when destroyed
class TemplateFile
{
public:
  explicit TemplateFile(const std::string & text)
  {
    static int count = 0;
    path_ = std::filesystem::temp_directory_path() /
      ("audio2_http_stt_test_" +
      std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + "_" +
      std::to_string(count++) + ".json");
    std::ofstream(path_) << text;
  }
  ~TemplateFile()
  {
    std::error_code error;
    std::filesystem::remove(path_, error);
  }
  const std::filesystem::path & path() const {return path_;}

private:
  std::filesystem::path path_;
};

// An OpenAI-style template for the server at port
std::string openai_template(unsigned short port, const std::string & extra = "")
{
  // Inside {{ }}, inja's own quotes, unescaped, as in the installed templates
  std::string text = R"T({"url": "http://127.0.0.1:)T" + std::to_string(port) +
    R"T(/v1/audio/transcriptions", "headers": ["Authorization: Bearer key"],
    "fields": {"model": "{{ default(model, "whisper-1") }}",
    "language": "{{ default(language, "") }}", "prompt": "{{ default(prompt, "") }}",
    "response_format": "json"})T";
  return text + extra + "}";
}

// An engine for template, with the energy detector and short settings
std::unique_ptr<HttpSttEngine> make_engine(const std::filesystem::path & path)
{
  auto engine = std::make_unique<HttpSttEngine>(path);
  HttpSttSettings settings;
  settings.segmenter.threshold = 0.5f;
  settings.segmenter.min_silence = RATE / 2;
  settings.segmenter.min_speech = RATE / 4;
  settings.segmenter.pad = RATE / 10;
  settings.segmenter.max_speech = 20 * RATE;
  settings.limits.connect_timeout_s = 5;
  settings.limits.stall_timeout_s = 5;
  engine->configure(settings, HttpSttEngine::DetectorPtr(new EnergyVoiceDetector(),
    [](audio2_stream::VoiceDetector * d) {delete d;}));
  return engine;
}

// seconds of a 440 Hz tone at amplitude (0 for silence)
std::vector<float> tone(double seconds, float amplitude)
{
  std::vector<float> samples(static_cast<std::size_t>(seconds * RATE));
  for (std::size_t i = 0; i < samples.size(); ++i) {
    samples[i] = amplitude * static_cast<float>(std::sin(2 * M_PI * 440.0 * i / RATE));
  }
  return samples;
}

std::vector<float> join(std::initializer_list<std::vector<float>> parts)
{
  std::vector<float> all;
  for (const auto & part : parts) {
    all.insert(all.end(), part.begin(), part.end());
  }
  return all;
}

// Transcribe audio with a session of engine, fed in pieces of 100 ms; return the results
std::vector<SttTranscript> run_session(
  HttpSttEngine & engine, const std::vector<float> & audio, const SttParams & params = {})
{
  std::vector<SttTranscript> results;
  std::atomic<bool> stop{false};
  std::string error;
  auto session = engine.start(params, [&](const SttTranscript & t) {results.push_back(t);},
      stop, error);
  EXPECT_NE(session, nullptr) << error;
  if (!session) {
    return results;
  }
  const std::size_t piece = RATE / 10;
  for (std::size_t at = 0; at < audio.size(); at += piece) {
    auto feed_error = session->feed(audio.data() + at, std::min(piece, audio.size() - at));
    EXPECT_FALSE(feed_error.has_value()) << *feed_error;
  }
  auto finish_error = session->finish();
  EXPECT_FALSE(finish_error.has_value()) << *finish_error;
  return results;
}

std::size_t count_of(const std::string & text, const std::string & part)
{
  std::size_t count = 0;
  for (auto at = text.find(part); at != std::string::npos; at = text.find(part, at + 1)) {
    count++;
  }
  return count;
}

}  // namespace

TEST(EncodeWav16, HeaderAndSamples)
{
  const std::vector<float> samples{0.0f, 0.5f, -1.0f, 2.0f};
  auto wav = audio2_stream::encode_wav16(samples.data(), samples.size(), 16000);
  ASSERT_EQ(wav.size(), 44u + 8u);
  EXPECT_EQ(std::string(wav.begin(), wav.begin() + 4), "RIFF");
  EXPECT_EQ(std::string(wav.begin() + 8, wav.begin() + 16), "WAVEfmt ");
  auto get16 = [&](std::size_t at) {
      return static_cast<int16_t>(wav[at] | (wav[at + 1] << 8));
    };
  auto get32 = [&](std::size_t at) {
      return static_cast<uint32_t>(wav[at] | (wav[at + 1] << 8) | (wav[at + 2] << 16) |
             (wav[at + 3] << 24));
    };
  EXPECT_EQ(get32(4), 36u + 8u);
  EXPECT_EQ(get16(22), 1) << "mono";
  EXPECT_EQ(get32(24), 16000u);
  EXPECT_EQ(get16(34), 16) << "bits";
  EXPECT_EQ(std::string(wav.begin() + 36, wav.begin() + 40), "data");
  EXPECT_EQ(get32(40), 8u);
  EXPECT_EQ(get16(44), 0);
  EXPECT_EQ(get16(46), 16384);
  EXPECT_EQ(get16(48), -32767);
  EXPECT_EQ(get16(50), 32767) << "clipped";
}

namespace
{

std::vector<uint8_t> bytes(const std::string & text)
{
  return std::vector<uint8_t>(text.begin(), text.end());
}

// Parse reply with format; the error, if any
std::optional<std::string> parse(
  const std::string & reply, Transcription & result, const ReplyFormat & format = {})
{
  return audio2_stream::parse_transcription(bytes(reply), format, 0.6f, result);
}

ReplyFormat verbose_format()
{
  ReplyFormat format;
  format.language = "/language";
  format.segments = "/segments";
  return format;
}

}  // namespace

TEST(ParseTranscription, JsonPlainAndErrors)
{
  Transcription result;
  EXPECT_EQ(parse(R"({"text": " Hello. "})", result), std::nullopt);
  EXPECT_EQ(result.text, "Hello.");
  EXPECT_EQ(result.language, "");
  EXPECT_LT(result.confidence, 0.0f);
  ReplyFormat nested;
  nested.text = "/results/0/transcript";
  EXPECT_EQ(parse(R"({"results": [{"transcript": "deep"}]})", result, nested), std::nullopt);
  EXPECT_EQ(result.text, "deep");
  EXPECT_EQ(parse("plain words\n", result), std::nullopt);
  EXPECT_EQ(result.text, "plain words");
  EXPECT_EQ(parse(" [BLANK_AUDIO]\n", result), std::nullopt);
  EXPECT_EQ(result.text, "") << "a note of a sound is not speech";
  EXPECT_NE(parse(R"({"other": 1})", result), std::nullopt);
  ReplyFormat bad;
  bad.text = "text";
  EXPECT_NE(parse(R"({"text": "x"})", result, bad), std::nullopt) << "not a JSON pointer";
}

// A verbose_json reply, as whisper.cpp's server gives it
TEST(ParseTranscription, SegmentsGiveConfidenceAndDropNonSpeech)
{
  const std::string reply =
    R"J({"task": "transcribe", "language": "en", "text": "x",
    "segments": [
      {"text": " Ask not", "avg_logprob": -0.1, "no_speech_prob": 0.01},
      {"text": " (wind blowing)", "avg_logprob": -0.5, "no_speech_prob": 0.1},
      {"text": " Thank you.", "avg_logprob": -2.0, "no_speech_prob": 0.9},
      {"text": " for you.", "avg_logprob": -0.3, "no_speech_prob": 0.2}]})J";
  Transcription result;
  ASSERT_EQ(parse(reply, result, verbose_format()), std::nullopt);
  EXPECT_EQ(result.text, "Ask not for you.");
  EXPECT_EQ(result.language, "en");
  EXPECT_NEAR(result.confidence, (std::exp(-0.1) + std::exp(-0.3)) / 2, 1e-4);
}

// OpenAI's and Groq's verbose_json name the language; no segments falls back to the text
TEST(ParseTranscription, LanguageNamesAndNoSegments)
{
  Transcription result;
  ASSERT_EQ(parse(R"({"language": "English", "text": " Hi.", "segments": []})", result,
    verbose_format()), std::nullopt);
  EXPECT_EQ(result.text, "Hi.");
  EXPECT_EQ(result.language, "en");
  EXPECT_LT(result.confidence, 0.0f);
  ASSERT_EQ(parse(R"({"text": "Hola."})", result, verbose_format()), std::nullopt);
  EXPECT_EQ(result.language, "") << "a reply without the language";
  EXPECT_EQ(audio2_stream::language_code("haitian creole"), "ht");
  EXPECT_EQ(audio2_stream::language_code("DE"), "de");
  EXPECT_EQ(audio2_stream::language_code("Klingon"), "Klingon");
}

TEST(EnergyVoiceDetector, ProbabilityFollowsLevel)
{
  const auto silence = tone(0.032, 0.0f);
  const auto loud = tone(0.032, 0.1f);  // About -23 dBFS
  EXPECT_EQ(EnergyVoiceDetector::probability(silence.data(), silence.size(), -40.0), 0.0f);
  EXPECT_EQ(EnergyVoiceDetector::probability(loud.data(), loud.size(), -40.0), 1.0f);
  // A level 2 dB above the threshold is 0.6
  const double rms = 0.1 / std::sqrt(2.0);
  const double db = 20.0 * std::log10(rms);
  EXPECT_NEAR(EnergyVoiceDetector::probability(loud.data(), loud.size(), db - 2.0), 0.6, 0.01);
}

TEST(HttpSttEngine, SendsOpenAiRequest)
{
  FakeServer server(always(json_reply("Hello there.")));
  TemplateFile file(openai_template(server.port()));
  auto engine = make_engine(file.path());
  const auto audio = tone(0.5, 0.2f);
  SttParams params;
  params.language = "en";
  std::atomic<bool> stop{false};
  Transcription text;
  auto error = engine->transcribe(audio.data(), audio.size(), params, stop, text);
  ASSERT_EQ(error, std::nullopt) << *error;
  EXPECT_EQ(text.text, "Hello there.");

  auto requests = server.requests();
  ASSERT_EQ(requests.size(), 1u);
  const auto & request = requests[0];
  EXPECT_EQ(request.rfind("POST /v1/audio/transcriptions ", 0), 0u) << request;
  EXPECT_NE(request.find("Authorization: Bearer key\r\n"), std::string::npos);
  EXPECT_NE(lower(request).find("content-type: multipart/form-data; boundary="),
    std::string::npos);
  EXPECT_EQ(lower(request).find("expect:"), std::string::npos) << "no 100-continue wait";
  EXPECT_NE(request.find("name=\"model\"\r\n\r\nwhisper-1\r\n"), std::string::npos) << request;
  EXPECT_NE(request.find("name=\"language\"\r\n\r\nen\r\n"), std::string::npos);
  EXPECT_NE(request.find("name=\"response_format\"\r\n\r\njson\r\n"), std::string::npos);
  EXPECT_NE(request.find("name=\"file\"; filename=\"speech.wav\""), std::string::npos);
  EXPECT_NE(request.find("Content-Type: audio/wav"), std::string::npos);
  // The WAV file: its header, and 0.5 s of 16-bit samples
  auto riff = request.find("RIFF");
  ASSERT_NE(riff, std::string::npos);
  EXPECT_EQ(request.substr(riff + 8, 4), "WAVE");
  EXPECT_GE(request.size() - riff, 44u + 2u * audio.size());
}

TEST(HttpSttEngine, EmptyFieldsLeftOutAndModelGiven)
{
  FakeServer server(always(json_reply("x")));
  TemplateFile file(openai_template(server.port()));
  auto engine = make_engine(file.path());
  const auto audio = tone(0.3, 0.2f);
  SttParams params;
  params.model = "gpt-4o-transcribe";
  std::atomic<bool> stop{false};
  Transcription text;
  ASSERT_EQ(engine->transcribe(audio.data(), audio.size(), params, stop, text), std::nullopt);
  auto request = server.requests().at(0);
  EXPECT_EQ(request.find("name=\"language\""), std::string::npos) << "an empty field is left out";
  EXPECT_EQ(request.find("name=\"prompt\""), std::string::npos) << "no prompt function";
  EXPECT_NE(request.find("name=\"model\"\r\n\r\ngpt-4o-transcribe\r\n"), std::string::npos);
}

// The prompt is read for each request, so that a change applies to the next, and escaped
TEST(HttpSttEngine, PromptReadForEachRequest)
{
  FakeServer server(always(json_reply("x")));
  TemplateFile file(openai_template(server.port()));
  auto engine = make_engine(file.path());
  const auto audio = tone(0.3, 0.2f);
  std::string prompt = "Kent and Rosie.";
  SttParams params;
  params.prompt = [&prompt]() {return prompt;};
  std::atomic<bool> stop{false};
  Transcription text;
  ASSERT_EQ(engine->transcribe(audio.data(), audio.size(), params, stop, text), std::nullopt);
  prompt = "Say \"hi\" \\ {{ wave }}";
  ASSERT_EQ(engine->transcribe(audio.data(), audio.size(), params, stop, text), std::nullopt);
  prompt.clear();
  ASSERT_EQ(engine->transcribe(audio.data(), audio.size(), params, stop, text), std::nullopt);
  auto requests = server.requests();
  ASSERT_EQ(requests.size(), 3u);
  EXPECT_NE(requests[0].find("name=\"prompt\"\r\n\r\nKent and Rosie.\r\n"), std::string::npos)
    << requests[0];
  EXPECT_NE(requests[1].find("name=\"prompt\"\r\n\r\nSay \"hi\" \\ {{ wave }}\r\n"),
    std::string::npos) << requests[1];
  EXPECT_EQ(requests[2].find("name=\"prompt\""), std::string::npos)
    << "an empty prompt is left out";
}

TEST(HttpSttEngine, ServerErrorReported)
{
  FakeServer server(always(http_response(401,
    R"({"error": {"message": "Incorrect API key provided"}})", "application/json")));
  TemplateFile file(openai_template(server.port()));
  auto engine = make_engine(file.path());
  const auto audio = tone(0.3, 0.2f);
  std::atomic<bool> stop{false};
  Transcription text;
  EXPECT_EQ(engine->transcribe(audio.data(), audio.size(), {}, stop, text),
    "HTTP error code: 401: Incorrect API key provided");
}

TEST(HttpSttEngine, TemplateErrors)
{
  const auto audio = tone(0.3, 0.2f);
  std::atomic<bool> stop{false};
  Transcription text;
  {
    TemplateFile file(R"({"url": "http://127.0.0.1:9/", "headers": ["Content-Type: x"]})");
    auto error = make_engine(file.path())->transcribe(audio.data(), audio.size(), {}, stop,
        text);
    ASSERT_TRUE(error.has_value());
    EXPECT_NE(error->find("Content-Type"), std::string::npos) << *error;
  }
  {
    TemplateFile file(R"({"url": "http://127.0.0.1:9/", "fields": {"a": [1]}})");
    auto error = make_engine(file.path())->transcribe(audio.data(), audio.size(), {}, stop,
        text);
    ASSERT_TRUE(error.has_value());
    EXPECT_NE(error->find("field a"), std::string::npos) << *error;
  }
  {
    TemplateFile file(R"({"headers": []})");
    auto error = make_engine(file.path())->transcribe(audio.data(), audio.size(), {}, stop,
        text);
    ASSERT_TRUE(error.has_value());
    EXPECT_NE(error->find("url"), std::string::npos) << *error;
  }
}

TEST(HttpSttEngine, TextPointerAndFileFieldFromTemplate)
{
  FakeServer server(always(http_response(200, R"({"result": {"words": "custom"}})",
    "application/json")));
  TemplateFile file(openai_template(server.port(),
    R"(, "file_field": "audio", "reply": {"text": "/result/words"})"));
  auto engine = make_engine(file.path());
  const auto audio = tone(0.3, 0.2f);
  std::atomic<bool> stop{false};
  Transcription text;
  ASSERT_EQ(engine->transcribe(audio.data(), audio.size(), {}, stop, text), std::nullopt);
  EXPECT_EQ(text.text, "custom");
  EXPECT_NE(server.requests().at(0).find("name=\"audio\"; filename="), std::string::npos);
}

TEST(HttpSttEngine, StopEndsStalledRequest)
{
  FakeServer server([](std::size_t, const std::string &, const std::atomic<bool> & done) {
      while (!done) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      return std::string();
    });
  TemplateFile file(openai_template(server.port()));
  auto engine = make_engine(file.path());
  const auto audio = tone(0.3, 0.2f);
  std::atomic<bool> stop{false};
  std::thread stopper([&stop] {
      std::this_thread::sleep_for(std::chrono::milliseconds(300));
      stop = true;
    });
  const auto start = std::chrono::steady_clock::now();
  Transcription text;
  EXPECT_EQ(engine->transcribe(audio.data(), audio.size(), {}, stop, text), std::nullopt);
  stopper.join();
  EXPECT_LT(std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count(), 3.0);
  EXPECT_TRUE(text.text.empty());
}

// A session finds each utterance with the energy detector, and sends it when it ends
TEST(HttpSttEngine, SessionSendsEachUtterance)
{
  FakeServer server([](std::size_t index, const std::string &, const std::atomic<bool> &) {
      return json_reply(index == 0 ? "first" : "second");
    });
  TemplateFile file(openai_template(server.port()));
  auto engine = make_engine(file.path());
  const auto audio = join(
    {tone(0.5, 0.0f), tone(1.0, 0.2f), tone(1.0, 0.0f), tone(0.6, 0.2f), tone(0.2, 0.0f)});
  SttParams params;
  params.language = "en";
  auto results = run_session(*engine, audio, params);

  ASSERT_EQ(results.size(), 2u);
  EXPECT_EQ(results[0].text, "first");
  EXPECT_TRUE(results[0].is_final);
  EXPECT_EQ(results[0].language, "en");
  // Speech from 0.5 to 1.5 s, padded by 0.1 s, to within a detector window (32 ms)
  EXPECT_NEAR(results[0].start_seconds, 0.4, 0.04);
  EXPECT_NEAR(results[0].end_seconds, 1.6, 0.04);
  EXPECT_EQ(results[1].text, "second");
  EXPECT_NEAR(results[1].start_seconds, 2.4, 0.04);
  EXPECT_EQ(server.requests().size(), 2u);
}

TEST(HttpSttEngine, UtterancesShareConnection)
{
  FakeServer server([](std::size_t index, const std::string &, const std::atomic<bool> &) {
      return keep_alive_json_reply(index == 0 ? "first" : "second");
    });
  TemplateFile file(openai_template(server.port()));
  auto engine = make_engine(file.path());
  const auto audio = join(
    {tone(0.5, 0.0f), tone(1.0, 0.2f), tone(1.0, 0.0f), tone(0.6, 0.2f), tone(0.2, 0.0f)});
  auto results = run_session(*engine, audio);
  ASSERT_EQ(results.size(), 2u);
  EXPECT_EQ(results[0].text, "first");
  EXPECT_EQ(results[1].text, "second");

  // A later session of the engine uses the same connection too
  results = run_session(*engine, audio);
  ASSERT_EQ(results.size(), 2u);
  EXPECT_EQ(server.requests().size(), 4u);
  EXPECT_EQ(server.connections(), 1);
}

TEST(HttpSttEngine, SilenceSendsNothing)
{
  FakeServer server(always(json_reply("never")));
  TemplateFile file(openai_template(server.port()));
  auto engine = make_engine(file.path());
  auto results = run_session(*engine, tone(2.0, 0.0f));
  EXPECT_TRUE(results.empty());
  EXPECT_TRUE(server.requests().empty());
}

// A failed request loses its utterance, but the session goes on
TEST(HttpSttEngine, FailedRequestDoesNotEndSession)
{
  FakeServer server([](std::size_t index, const std::string &, const std::atomic<bool> &) {
      return index == 0 ? http_response(500, "overloaded", "text/plain") : json_reply("later");
    });
  TemplateFile file(openai_template(server.port()));
  auto engine = make_engine(file.path());
  auto results = run_session(*engine, join({tone(0.7, 0.2f), tone(1.0, 0.0f), tone(0.7, 0.2f)}));
  ASSERT_EQ(results.size(), 1u);
  EXPECT_EQ(results[0].text, "later");
  EXPECT_EQ(server.requests().size(), 2u);
}

class HttpSttNodeTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
    static int count = 0;
    node_ = std::make_shared<rclcpp::Node>("http_stt_test_" + std::to_string(count++));
  }

  rclcpp::Node::SharedPtr node_;
};

TEST_F(HttpSttNodeTest, InitializeChoosesDetector)
{
  TemplateFile file(openai_template(9));
  {
    node_->declare_parameter("one.vad", std::string("energy"));
    HttpSttEngine engine(file.path());
    ASSERT_EQ(engine.initialize(*node_, "one"), std::nullopt);
    EXPECT_EQ(engine.detector_name(), "energy");
    EXPECT_TRUE(node_->has_parameter("energy.threshold_db"));
    EXPECT_EQ(engine.input_format().samplerate, 16000);
  }
  {
    node_->declare_parameter("two.vad", std::string("no-such-detector"));
    HttpSttEngine engine(file.path());
    auto error = engine.initialize(*node_, "two");
    ASSERT_TRUE(error.has_value());
    EXPECT_NE(error->find("not installed"), std::string::npos) << *error;
  }
  {
    node_->declare_parameter("three.vad_threshold", 1.5);
    HttpSttEngine engine(file.path());
    EXPECT_TRUE(engine.initialize(*node_, "three").has_value());
  }
}

// The installed templates are providers, but never the fallback default
TEST_F(HttpSttNodeTest, RegistryLoadsTemplates)
{
  node_->declare_parameter(SttEngineRegistry::DEFAULT_PROVIDER_PARAMETER, std::string(""));
  SttEngineRegistry registry(*node_);
  for (const char * name : {"openai", "groq", "whisper_server", "wlk"}) {
    EXPECT_NE(registry.find(name), nullptr) << name;
    EXPECT_NE(registry.default_provider(), name);
  }
  EXPECT_EQ(count_of(registry.default_provider(), "openai"), 0u);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
