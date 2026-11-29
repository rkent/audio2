#include "BuiltinTtsEngines.hpp"

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include "format.hpp"
#include <thread>
#include <utility>

#include <curl/curl.h>
#include <inja/inja.hpp>
#include <nlohmann/json.hpp>
#include <sndfile.hh>

#include "audio2_stream/buffer_file.hpp"
#include "audio2_stream/config.hpp"
#include "subprocess.hpp"

namespace audio2_stream
{

namespace
{

auto engine_logger = rclcpp::get_logger("audio2_stream/tts");

uint16_t read_le16(const uint8_t * bytes)
{
  return static_cast<uint16_t>(bytes[0] | bytes[1] << 8);
}

uint32_t read_le32(const uint8_t * bytes)
{
  return static_cast<uint32_t>(bytes[0]) | static_cast<uint32_t>(bytes[1]) << 8 |
         static_cast<uint32_t>(bytes[2]) << 16 | static_cast<uint32_t>(bytes[3]) << 24;
}

std::size_t sample_bytes(TtsSampleFormat format)
{
  return format == TtsSampleFormat::S16 ? 2 : 4;
}

}  // namespace

// WavStreamParser

WavStreamParser::WavStreamParser(
  TtsEngine::FormatCallback on_format,
  TtsEngine::AudioCallback on_audio)
: on_format_(std::move(on_format)), on_audio_(std::move(on_audio))
{
}

bool WavStreamParser::fail(std::string message)
{
  error_ = std::move(message);
  stopped_ = true;
  return false;
}

bool WavStreamParser::feed(const uint8_t * data, std::size_t size)
{
  if (stopped_) {
    return false;
  }
  if (!format_) {
    header_.insert(header_.end(), data, data + size);
    return parse_header();
  }
  return emit(data, size);
}

bool WavStreamParser::parse_header()
{
  // RIFF header: "RIFF", size, "WAVE"; then chunks of id, size and data until "data"
  if (header_.size() < 12) {
    return true;
  }
  if (header_.size() > 1024 * 1024) {
    return fail("WAV header is too long");
  }
  if (std::memcmp(header_.data(), "RIFF", 4) != 0 ||
    std::memcmp(header_.data() + 8, "WAVE", 4) != 0)
  {
    return fail("output is not a WAV file");
  }
  std::size_t offset = 12;
  std::optional<TtsAudioFormat> format;
  while (header_.size() >= offset + 8) {
    const uint8_t * chunk = header_.data() + offset;
    uint32_t chunk_size = read_le32(chunk + 4);
    if (std::memcmp(chunk, "data", 4) == 0) {
      if (!format) {
        return fail("WAV file has no format before its audio");
      }
      format_ = format;
      frame_bytes_ = static_cast<std::size_t>(format->channels) *
        sample_bytes(format->sample_format);
      // Programs writing to a pipe cannot know the length, and write 0 or a large placeholder
      if (chunk_size != 0 && chunk_size < 0x7f000000) {
        data_remaining_ = chunk_size;
      }
      if (!on_format_(*format_)) {
        stopped_ = true;
        return false;
      }
      std::vector<uint8_t> rest(header_.begin() + offset + 8, header_.end());
      header_.clear();
      return emit(rest.data(), rest.size());
    }
    // Chunks are padded to an even size
    std::size_t padded = chunk_size + (chunk_size & 1);
    if (std::memcmp(chunk, "fmt ", 4) == 0) {
      if (header_.size() < offset + 8 + chunk_size) {
        return true;  // Wait for the rest of the chunk
      }
      if (chunk_size < 16) {
        return fail("WAV format chunk is too short");
      }
      const uint8_t * fmt = chunk + 8;
      uint16_t tag = read_le16(fmt);
      uint16_t channels = read_le16(fmt + 2);
      uint32_t samplerate = read_le32(fmt + 4);
      uint16_t bits = read_le16(fmt + 14);
      if (tag == 0xFFFE && chunk_size >= 26) {  // WAVE_FORMAT_EXTENSIBLE: tag in the subformat
        tag = read_le16(fmt + 24);
      }
      TtsSampleFormat sample_format;
      if (tag == 1 && bits == 16) {
        sample_format = TtsSampleFormat::S16;
      } else if (tag == 1 && bits == 32) {
        sample_format = TtsSampleFormat::S32;
      } else if (tag == 3 && bits == 32) {
        sample_format = TtsSampleFormat::F32;
      } else {
        return fail(audio2_stream::format("unsupported WAV sample format (format {}, {} bits)", tag,
            bits));
      }
      if (channels == 0) {
        return fail("WAV file has no channels");
      }
      format = TtsAudioFormat{static_cast<int>(samplerate), channels, sample_format};
    }
    offset += 8 + padded;
  }
  // The header is parsed again from the start when more of it arrives
  return true;
}

bool WavStreamParser::emit(const uint8_t * data, std::size_t size)
{
  if (data_remaining_) {
    size = static_cast<std::size_t>(std::min<uint64_t>(size, *data_remaining_));
    *data_remaining_ -= size;
  }
  // Complete a frame left over from the last piece first
  if (!partial_.empty()) {
    std::size_t take = std::min(frame_bytes_ - partial_.size(), size);
    partial_.insert(partial_.end(), data, data + take);
    data += take;
    size -= take;
    if (partial_.size() < frame_bytes_) {
      return true;
    }
    if (!on_audio_(partial_.data(), 1)) {
      stopped_ = true;
      return false;
    }
    partial_.clear();
  }
  std::size_t frames = size / frame_bytes_;
  if (frames > 0 && !on_audio_(data, frames)) {
    stopped_ = true;
    return false;
  }
  partial_.assign(data + frames * frame_bytes_, data + size);
  return true;
}

// run_program_streaming

std::optional<std::string> run_program_streaming(
  const std::vector<std::string> & argv,
  const std::string & input,
  const std::function<bool(const uint8_t * data, std::size_t size)> & on_output,
  const std::atomic<bool> & stop,
  std::atomic<uint32_t> & wake_seq,
  std::optional<int> & exit_code)
{
  Subprocess child;
  if (auto error = child.start(argv)) {
    return error;
  }
  // Written from a separate thread, so a program that writes output before reading all its
  // input cannot deadlock
  std::thread writer([&child, &input]() {
      child.write(input.data(), input.size());
      child.close_stdin();
    });
  // Terminates the program once stop is set, which ends the read below
  std::atomic<bool> done{false};
  std::thread watcher([&]() {
      for (;; ) {
        uint32_t seq = wake_seq.load();
        if (done.load()) {
          return;
        }
        if (stop.load()) {
          child.terminate();
          return;
        }
        wake_seq.wait(seq);
      }
    });

  uint8_t buffer[4096];
  long n;
  bool wanted = true;
  while ((n = child.read(buffer, sizeof(buffer))) > 0) {
    if (!on_output(buffer, static_cast<std::size_t>(n))) {
      wanted = false;
      break;
    }
  }
  if (!wanted) {
    child.terminate();
  }
  done.store(true);
  wake_seq.fetch_add(1);
  wake_seq.notify_all();
  watcher.join();
  writer.join();
  exit_code = child.wait();
  return std::nullopt;
}

void ProgramEngine::wake()
{
  wake_seq_.fetch_add(1);
  wake_seq_.notify_all();
}

// EspeakEngine

EspeakEngine::EspeakEngine(std::vector<std::string> programs)
: programs_(std::move(programs))
{
}

std::optional<std::string> EspeakEngine::initialize(rclcpp::Node &, const std::string &)
{
  return std::nullopt;
}

std::optional<std::string> EspeakEngine::synthesize(
  const TtsParams & params, const FormatCallback & on_format,
  const AudioCallback & on_audio, const std::atomic<bool> & stop)
{
  std::string tried;
  for (const auto & program : programs_) {
    // The text is passed on stdin, so it can never be taken for an option
    WavStreamParser parser(on_format, on_audio);
    std::optional<int> exit_code;
    auto error = run_program_streaming(
      {program, "--stdout", "--stdin"}, params.text,
      [&parser](const uint8_t * data, std::size_t size) {return parser.feed(data, size);},
      stop, wake_seq_, exit_code);
    if (error) {
      tried += (tried.empty() ? "" : "; ") + *error;
      continue;  // Not installed; try the next
    }
    if (parser.error()) {
      return program + ": " + *parser.error();
    }
    if (stop.load()) {
      return std::nullopt;
    }
    if (exit_code != 0) {
      return audio2_stream::format("{} failed with code {}", program, exit_code.value_or(-1));
    }
    if (!parser.has_format()) {
      return program + " produced no audio";
    }
    return std::nullopt;
  }
  return "neither espeak-ng nor espeak could be run: " + tried;
}

// PiperEngine

PiperEngine::PiperEngine(std::vector<std::string> command)
: command_(std::move(command))
{
}

std::optional<std::string> PiperEngine::initialize(rclcpp::Node &, const std::string &)
{
  return std::nullopt;
}

int PiperEngine::samplerate_for_voice(const std::string & voice)
{
  return voice.size() >= 3 && voice.substr(voice.size() - 3) == "low" ? 16000 : 22050;
}

std::optional<std::string> PiperEngine::synthesize(
  const TtsParams & params, const FormatCallback & on_format,
  const AudioCallback & on_audio, const std::atomic<bool> & stop)
{
  std::string voice = params.voice.empty() ? DEFAULT_VOICE : params.voice;
  if (voice.starts_with("-")) {
    return "invalid piper voice " + voice;  // Would be taken as an option
  }
  if (!on_format({samplerate_for_voice(voice), 1, TtsSampleFormat::S16})) {
    return std::nullopt;
  }
  // With no text arguments, piper reads the text from stdin, so it can never be taken for an
  // option
  auto argv = command_;
  argv.insert(argv.end(), {"--output-raw", "-m", voice, "--data-dir", PIPER_DATA_DIR});
  uint8_t odd_byte = 0;
  bool have_odd_byte = false;
  bool any_audio = false;
  std::optional<int> exit_code;
  auto error = run_program_streaming(argv, params.text,
      [&](const uint8_t * data, std::size_t size) {
        any_audio = any_audio || size > 0;
        // Samples are 2 bytes, and a read may end in the middle of one
        if (have_odd_byte) {
          uint8_t sample[2] = {odd_byte, data[0]};
          if (!on_audio(sample, 1)) {
            return false;
          }
          data++;
          size--;
          have_odd_byte = false;
        }
        if (size / 2 > 0 && !on_audio(data, size / 2)) {
          return false;
        }
        if (size % 2) {
          odd_byte = data[size - 1];
          have_odd_byte = true;
        }
        return true;
      },
      stop, wake_seq_, exit_code);
  if (error) {
    return "cannot run piper: " + *error;
  }
  if (stop.load()) {
    return std::nullopt;
  }
  if (exit_code != 0) {
    return audio2_stream::format("piper failed with code {}", exit_code.value_or(-1));
  }
  if (!any_audio) {
    return std::string("piper produced no audio");
  }
  return std::nullopt;
}

// decode_sound_file

std::optional<std::string> decode_sound_file(
  const std::vector<uint8_t> & file, const TtsEngine::FormatCallback & on_format,
  const TtsEngine::AudioCallback & on_audio, const std::atomic<bool> & stop)
{
  VIO_SOUNDFILE_HANDLE vio_handle;
  if (auto error = ropen_vio_from_vector(file, vio_handle)) {
    return error;
  }
  SndfileHandle & sound = vio_handle.fileh;
  int channels = sound.channels();
  if (!on_format({sound.samplerate(), channels, TtsSampleFormat::F32})) {
    return std::nullopt;
  }
  constexpr int PIECE_FRAMES = 1024;
  std::vector<float> piece(static_cast<std::size_t>(PIECE_FRAMES) * channels);
  while (!stop.load()) {
    int samples = sfg_read(sound, SFG_FLOAT, piece.data(), PIECE_FRAMES * channels);
    if (samples <= 0) {
      break;
    }
    if (!on_audio(piece.data(), static_cast<std::size_t>(samples / channels))) {
      break;
    }
  }
  return std::nullopt;
}

// HttpTemplateEngine

namespace
{

// A string escaped for use between the quotes of a JSON string literal. Invalid UTF-8 is
// replaced rather than throwing.
std::string json_string_contents(const std::string & value)
{
  std::string quoted = nlohmann::json(value).dump(-1, ' ', false,
      nlohmann::json::error_handler_t::replace);
  return quoted.substr(1, quoted.size() - 2);
}

size_t write_callback(void * contents, size_t size, size_t nmemb, void * userp)
{
  size_t bytes = size * nmemb;
  auto * buffer = static_cast<std::vector<uint8_t> *>(userp);
  auto * data = static_cast<uint8_t *>(contents);
  buffer->insert(buffer->end(), data, data + bytes);
  return bytes;
}

// Called by curl during the transfer; a nonzero return aborts it
int progress_callback(void * userp, curl_off_t, curl_off_t, curl_off_t, curl_off_t)
{
  return static_cast<const std::atomic<bool> *>(userp)->load() ? 1 : 0;
}

}  // namespace

HttpTemplateEngine::HttpTemplateEngine(std::filesystem::path template_path)
: template_path_(std::move(template_path))
{
}

std::optional<std::string> HttpTemplateEngine::initialize(rclcpp::Node &, const std::string &)
{
  return std::nullopt;
}

std::optional<std::string> HttpTemplateEngine::synthesize(
  const TtsParams & params, const FormatCallback & on_format,
  const AudioCallback & on_audio, const std::atomic<bool> & stop)
{
  inja::Environment env;
  env.add_callback("env", 1, [](inja::Arguments & args) {
      std::string name = args.at(0)->get<std::string>();
      const char * value = std::getenv(name.c_str());
      return std::string(value ? value : "");
    });

  // Templates place the values inside JSON string literals ("{{ text }}"), so escape them as
  // JSON string contents. Otherwise a quote, backslash or newline in the request makes the
  // rendered JSON invalid, or injects other fields into it.
  nlohmann::json vars;
  if (!params.model.empty()) {
    vars["model"] = json_string_contents(params.model);
  }
  if (!params.format.empty()) {
    vars["format"] = json_string_contents(params.format);
  }
  if (!params.voice.empty()) {
    vars["voice"] = json_string_contents(params.voice);
  }
  vars["text"] = json_string_contents(params.text);

  nlohmann::json request;
  try {
    inja::Template parsed = env.parse_template(template_path_.string());
    request = nlohmann::json::parse(env.render(parsed, vars));
  } catch (const std::exception & e) {
    return std::string("Template rendering failed: ") + e.what();
  }
  if (!request["url"].is_string()) {
    return std::string("Template rendering failed: url is not a string");
  } else if (!request["headers"].is_array()) {
    return std::string("Template rendering failed: headers is not an array");
  } else if (!request["body"].is_object()) {
    return std::string("Template rendering failed: body is not an object");
  }
  for (const auto & header : request["headers"]) {
    if (!header.is_string()) {
      return std::string("Template rendering failed: a header is not a string");
    }
  }

  CURL * curl = curl_easy_init();
  if (!curl) {
    return std::string("Failed to initialize CURL");
  }
  std::string url = request["url"].get<std::string>();
  curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
  struct curl_slist * headers = nullptr;
  for (const auto & header : request["headers"]) {
    headers = curl_slist_append(headers, header.get<std::string>().c_str());
  }
  headers = curl_slist_append(headers, "Content-Type: application/json");
  curl_easy_setopt(curl, CURLOPT_HTTPHEADER, headers);
  std::string body = request["body"].dump();
  curl_easy_setopt(curl, CURLOPT_POSTFIELDS, body.c_str());
  curl_easy_setopt(curl, CURLOPT_SSL_VERIFYPEER, 1L);
  curl_easy_setopt(curl, CURLOPT_SSL_VERIFYHOST, 2L);
  std::vector<uint8_t> reply;
  curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, write_callback);
  curl_easy_setopt(curl, CURLOPT_WRITEDATA, static_cast<void *>(&reply));
  // Checked during the transfer (about once a second while waiting), so a stopped stream does
  // not wait for a slow server
  curl_easy_setopt(curl, CURLOPT_XFERINFOFUNCTION, progress_callback);
  curl_easy_setopt(curl, CURLOPT_XFERINFODATA, const_cast<std::atomic<bool> *>(&stop));
  curl_easy_setopt(curl, CURLOPT_NOPROGRESS, 0L);
  // Avoid signals, which are unsafe with several threads
  curl_easy_setopt(curl, CURLOPT_NOSIGNAL, 1L);

  RCLCPP_INFO(engine_logger, "Sending text-to-speech request to %s", url.c_str());
  CURLcode res = curl_easy_perform(curl);
  long http_code = 0;
  curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &http_code);
  curl_slist_free_all(headers);
  curl_easy_cleanup(curl);

  if (stop.load()) {
    return std::nullopt;
  }
  if (res != CURLE_OK) {
    return std::string("CURL error: ") + curl_easy_strerror(res);
  }
  if (http_code != 200) {
    return audio2_stream::format("HTTP error code: {}", http_code);
  }
  if (reply.empty()) {
    return std::string("No audio data received");
  }
  return decode_sound_file(reply, on_format, on_audio, stop);
}

}  // namespace audio2_stream
