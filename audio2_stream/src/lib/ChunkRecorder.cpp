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

#include "audio2_stream/ChunkRecorder.hpp"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <stdexcept>
#include <system_error>

#include "audio2_stream/buffer_file.hpp"
#include "audio2_stream/config.hpp"

namespace audio2_stream
{

namespace
{

namespace fs = std::filesystem;

// Frames read from a chunk at a time
constexpr int DECODE_FRAMES = 1024;
// Longest {description} in a file name
constexpr std::size_t MAX_DESCRIPTION = 60;

std::string lower_extension(const std::string & path)
{
  std::string ext = fs::path(path).extension().string();
  std::transform(ext.begin(), ext.end(), ext.begin(),
    [](unsigned char c) {return static_cast<char>(std::tolower(c));});
  return ext;
}

void replace_all(std::string & text, const std::string & from, const std::string & to)
{
  for (std::size_t pos = text.find(from); pos != std::string::npos;
    pos = text.find(from, pos + to.size()))
  {
    text.replace(pos, from.size(), to);
  }
}

std::string local_time_string()
{
  const std::time_t now = std::time(nullptr);
  std::tm tm{};
#ifdef _WIN32
  localtime_s(&tm, &now);
#else
  localtime_r(&now, &tm);
#endif
  char buffer[32];
  std::strftime(buffer, sizeof(buffer), "%Y%m%d-%H%M%S", &tm);
  return buffer;
}

std::string uuid_prefix(const std::array<uint8_t, 16> & uuid)
{
  char buffer[9];
  std::snprintf(buffer, sizeof(buffer), "%02x%02x%02x%02x", uuid[0], uuid[1], uuid[2], uuid[3]);
  return buffer;
}

}  // namespace

std::optional<std::string> decode_chunk_audio(const std::vector<uint8_t> & data, DecodedAudio & out)
{
  VIO_SOUNDFILE_HANDLE vio;
  if (auto err = ropen_vio_from_vector(data, vio)) {
    return err;
  }
  out.samplerate = vio.fileh.samplerate();
  out.channels = vio.fileh.channels();
  out.samples.clear();
  if (out.channels <= 0 || out.samplerate <= 0) {
    return "chunk has no audio format";
  }
  // The frame count in the header may be unset (the writer was still open), so read to the end
  std::vector<float> buffer(static_cast<std::size_t>(DECODE_FRAMES) * out.channels);
  while (true) {
    const sf_count_t frames = vio.fileh.readf(buffer.data(), DECODE_FRAMES);
    if (frames <= 0) {
      break;
    }
    out.samples.insert(out.samples.end(), buffer.begin(),
      buffer.begin() + frames * out.channels);
  }
  return std::nullopt;
}

std::optional<std::string> encode_chunk_audio(
  const float * samples, std::size_t frames, int channels, int samplerate, int sf_format,
  std::vector<uint8_t> & out)
{
  std::vector<unsigned char> file_buffer;
  VIO_SOUNDFILE_HANDLE vio;
  if (auto err = wopen_vio_to_vector(file_buffer, vio, SFG_FLOAT, sf_format, channels,
      samplerate, static_cast<int>(frames)))
  {
    return err;
  }
  std::vector<float> copy(samples, samples + frames * channels);
  const int count = static_cast<int>(copy.size());
  const int written = sfg_write_convert(vio.fileh, SFG_FLOAT, SFG_FLOAT,
      reinterpret_cast<char *>(copy.data()), count);
  if (written != count) {
    return "cannot encode audio: wrote " + std::to_string(written) + " of " +
           std::to_string(count) + " samples";
  }
  out.assign(file_buffer.data(), file_buffer.data() + vio.vio_data.length);
  return std::nullopt;
}

std::optional<int> record_format_for_path(const std::string & path)
{
  const std::string ext = lower_extension(path);
  if (ext == ".wav") {
    return SF_FORMAT_WAV | SF_FORMAT_FLOAT;
  }
  if (ext == ".flac") {
    return SF_FORMAT_FLAC | SF_FORMAT_PCM_16;
  }
  if (ext == ".ogg") {
    return SF_FORMAT_OGG | SF_FORMAT_VORBIS;
  }
  if (ext == ".opus") {
    return SF_FORMAT_OGG | SF_FORMAT_OPUS;
  }
  if (ext == ".mp3") {
    return SNDFILE_FORMAT_MPEG | SNDFILE_FORMAT_MPEG_LAYER_III;
  }
  return std::nullopt;
}

std::string sanitize_for_file_name(const std::string & text)
{
  std::string out;
  for (unsigned char c : text) {
    const bool keep = std::isalnum(c) || c == '-';
    if (keep) {
      out += static_cast<char>(c);
    } else if (!out.empty() && out.back() != '_') {
      out += '_';
    }
    if (out.size() >= MAX_DESCRIPTION) {
      break;
    }
  }
  while (!out.empty() && out.back() == '_') {
    out.pop_back();
  }
  return out.empty() ? "stream" : out;
}

std::string expand_record_pattern(const std::string & pattern, const RecordPatternValues & values)
{
  std::string path = pattern;
  if (path.rfind("~/", 0) == 0) {
#ifdef _WIN32
    const char * home = std::getenv("USERPROFILE");
#else
    const char * home = std::getenv("HOME");
#endif
    if (home) {
      path = std::string(home) + path.substr(1);
    }
  }
  const bool has_n = path.find("{n}") != std::string::npos;
  replace_all(path, "{time}", values.time);
  replace_all(path, "{description}", values.description);
  replace_all(path, "{uuid}", values.uuid);
  replace_all(path, "{n}", std::to_string(values.n));
  if (!has_n && values.n > 1) {
    // Insert the number before the extension in the string itself, so the pattern keeps its
    // own separators: rebuilding the path with fs::path would turn '/' into a backslash on Windows
    const std::size_t extension = fs::path(path).extension().string().size();
    path.insert(path.size() - extension, "_" + std::to_string(values.n));
  }
  return path;
}

ChunkRecorder::ChunkRecorder(Options options)
: options_(std::move(options))
{
  auto format = record_format_for_path(options_.pattern);
  if (!format) {
    throw std::invalid_argument("Cannot record to <" + options_.pattern +
            ">: the file name must end in .wav, .flac, .ogg, .opus or .mp3");
  }
  sf_format_ = *format;
}

ChunkRecorder::~ChunkRecorder()
{
  stop();
}

std::optional<std::string> ChunkRecorder::feed(
  const audio2_stream_msgs::msg::AudioChunk & chunk,
  Clock::time_point now)
{
  const UuidKey & key = chunk.header.uuid.uuid;
  const bool eos = chunk.header.sequence == audio2_stream_msgs::msg::StreamHeader::SEQUENCE_EOS;
  auto found = streams_.find(key);
  if (eos) {
    if (found != streams_.end()) {
      close_file(found->second);
      streams_.erase(found);
    }
    return std::nullopt;
  }
  if (found != streams_.end() && found->second.finished) {
    // Past max_seconds: ignore the rest, but keep it from looking like a new stream
    found->second.last_chunk = now;
    return std::nullopt;
  }

  DecodedAudio audio;
  if (auto err = decode_chunk_audio(chunk.data, audio)) {
    return "cannot decode chunk " + std::to_string(chunk.header.sequence) + ": " + *err;
  }
  const std::size_t frames = audio.frames();

  if (found != streams_.end() && (found->second.event.samplerate != audio.samplerate ||
    found->second.event.channels != audio.channels))
  {
    // A new format needs a new file; keep the stream's names and number its next file
    Stream & stream = found->second;
    close_file(stream);
    stream.event.samplerate = audio.samplerate;
    stream.event.channels = audio.channels;
    ++stream.names.n;
    if (auto err = open_file(stream)) {
      streams_.erase(found);
      return err;
    }
  }

  if (found == streams_.end()) {
    Stream stream;
    stream.event.description = chunk.header.description;
    stream.event.samplerate = audio.samplerate;
    stream.event.channels = audio.channels;
    stream.names.time = local_time_string();
    stream.names.description = sanitize_for_file_name(chunk.header.description);
    stream.names.uuid = uuid_prefix(key);
    stream.names.n = 1;
    if (auto err = open_file(stream)) {
      return err;
    }
    found = streams_.emplace(key, std::move(stream)).first;
  } else if (chunk.header.sequence <= found->second.last_sequence) {
    found->second.last_chunk = now;
    return "chunk " + std::to_string(chunk.header.sequence) + " of <" +
           chunk.header.description + "> is out of order or repeated; not recorded";
  }

  Stream & stream = found->second;
  std::optional<std::string> result;
  // Fill lost chunks with silence, so the recording keeps its timing
  if (stream.last_sequence > 0 && chunk.header.sequence > stream.last_sequence + 1 &&
    stream.chunk_frames > 0)
  {
    const int64_t lost = chunk.header.sequence - stream.last_sequence - 1;
    const int64_t gap = std::min<int64_t>(lost * static_cast<int64_t>(stream.chunk_frames),
        MAX_GAP_SECONDS * stream.event.samplerate);
    std::vector<float> silence(static_cast<std::size_t>(gap) * stream.event.channels, 0.0f);
    result = write(stream, silence.data(), static_cast<std::size_t>(gap));
    if (!result) {
      result = std::to_string(lost) + " chunks of <" + chunk.header.description +
        "> were lost; recorded silence in their place";
    }
  }
  stream.last_sequence = chunk.header.sequence;
  stream.chunk_frames = frames;
  stream.last_chunk = now;
  if (auto err = write(stream, audio.samples.data(), frames)) {
    result = err;
  }
  return result;
}

void ChunkRecorder::close_idle(Clock::time_point now)
{
  const auto timeout = std::chrono::duration<double>(options_.idle_timeout_s);
  for (auto it = streams_.begin(); it != streams_.end(); ) {
    if (now - it->second.last_chunk > timeout) {
      close_file(it->second);
      it = streams_.erase(it);
    } else {
      ++it;
    }
  }
}

void ChunkRecorder::stop()
{
  for (auto & entry : streams_) {
    close_file(entry.second);
  }
  streams_.clear();
}

std::optional<std::string> ChunkRecorder::open_file(Stream & stream)
{
  // Do not overwrite: take the next number whose file does not exist
  std::string path;
  for (;; ++stream.names.n) {
    path = expand_record_pattern(options_.pattern, stream.names);
    std::error_code ec;
    if (!fs::exists(path, ec)) {
      break;
    }
  }
  // Opus takes only these rates, and libsndfile's error would not say so
  if ((sf_format_ & SF_FORMAT_SUBMASK) == SF_FORMAT_OPUS) {
    const int rate = stream.event.samplerate;
    if (rate != 8000 && rate != 12000 && rate != 16000 && rate != 24000 && rate != 48000) {
      return "cannot record to " + path + ": Opus needs a sample rate of 8, 12, 16, 24 or 48 "
             "kHz, not " + std::to_string(rate) + " Hz";
    }
  }
  const fs::path parent = fs::path(path).parent_path();
  if (!parent.empty()) {
    std::error_code ec;
    fs::create_directories(parent, ec);
    if (ec) {
      return "cannot create directory " + parent.string() + ": " + ec.message();
    }
  }
  stream.file = SndfileHandle(path, SFM_WRITE, sf_format_, stream.event.channels,
      stream.event.samplerate);
  if (!stream.file || stream.file.error()) {
    std::string error = stream.file ? stream.file.strError() : "cannot open file";
    stream.file = SndfileHandle();
    return "cannot record to " + path + ": " + error;
  }
  // Keep a WAV header current, so the file can be read even if the node is killed. (Other
  // formats have no such header, and Ogg files are spoiled by asking.)
  if ((sf_format_ & SF_FORMAT_TYPEMASK) == SF_FORMAT_WAV) {
    stream.file.command(SFC_SET_UPDATE_HEADER_AUTO, nullptr, SF_TRUE);
  }
  // Clip rather than wrap samples outside [-1, 1] when writing integer formats
  stream.file.command(SFC_SET_CLIPPING, nullptr, SF_TRUE);
  stream.event.path = path;
  stream.event.frames = 0;
  if (on_opened) {
    on_opened(stream.event);
  }
  return std::nullopt;
}

void ChunkRecorder::close_file(Stream & stream)
{
  if (!stream.file) {
    return;
  }
  stream.file = SndfileHandle();  // closes the file, completing its header
  if (on_closed) {
    on_closed(stream.event);
  }
}

std::optional<std::string> ChunkRecorder::write(
  Stream & stream, const float * samples,
  std::size_t frames)
{
  const int channels = stream.event.channels;
  const auto to_frames = [&stream](double seconds) {
      return seconds > 0.0 ?
             std::max<int64_t>(1, static_cast<int64_t>(seconds * stream.event.samplerate)) : 0;
    };
  const int64_t max_frames = to_frames(options_.max_seconds);
  const int64_t split_frames = to_frames(options_.split_seconds);
  while (frames > 0 && !stream.finished) {
    if (!stream.file) {
      return "<" + stream.event.description + "> has no open file";
    }
    std::size_t count = frames;
    if (split_frames > 0) {
      if (stream.event.frames >= split_frames) {
        close_file(stream);
        ++stream.names.n;
        if (auto err = open_file(stream)) {
          return err;
        }
      }
      count = std::min<std::size_t>(count,
          static_cast<std::size_t>(split_frames - stream.event.frames));
    }
    if (max_frames > 0) {
      count = std::min<std::size_t>(count,
          static_cast<std::size_t>(max_frames - stream.total_frames));
    }
    const sf_count_t written = stream.file.writef(samples, static_cast<sf_count_t>(count));
    if (written != static_cast<sf_count_t>(count)) {
      return "cannot write to " + stream.event.path + ": " + stream.file.strError();
    }
    stream.event.frames += written;
    stream.total_frames += written;
    samples += count * channels;
    frames -= count;
    if (max_frames > 0 && stream.total_frames >= max_frames) {
      stream.event.reached_max = true;
      close_file(stream);
      stream.finished = true;
    }
  }
  return std::nullopt;
}

}  // namespace audio2_stream
