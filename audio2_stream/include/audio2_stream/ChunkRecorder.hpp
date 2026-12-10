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

#ifndef AUDIO2_STREAM__CHUNKRECORDER_HPP_
#define AUDIO2_STREAM__CHUNKRECORDER_HPP_

// Recording of audio streamed as AudioChunk messages to sound files (audio2_record_node).

#include <array>
#include <chrono>
#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include <sndfile.hh>
#include "audio2_stream/visibility_control.hpp"
#include "audio2_stream_msgs/msg/audio_chunk.hpp"

namespace audio2_stream
{

// Audio decoded from an AudioChunk's data, as interleaved float samples
struct DecodedAudio
{
  int samplerate = 0;
  int channels = 0;
  std::vector<float> samples;

  std::size_t frames() const
  {
    return channels > 0 ? samples.size() / static_cast<std::size_t>(channels) : 0;
  }
};

// Decode the data of an AudioChunk (an in-memory sound file, as MessageSink writes it)
AUDIO2_STREAM_PUBLIC
std::optional<std::string> decode_chunk_audio(
  const std::vector<uint8_t> & data,
  DecodedAudio & out);

// Encode frames frames of interleaved float audio as AudioChunk data, as MessageSink does,
// in sf_format (such as SF_FORMAT_DEFAULT)
AUDIO2_STREAM_PUBLIC
std::optional<std::string> encode_chunk_audio(
  const float * samples, std::size_t frames, int channels, int samplerate, int sf_format,
  std::vector<uint8_t> & out);

// The libsndfile format for a file name's extension: .wav (float samples), .flac (16 bit),
// .ogg (Vorbis), .opus (Ogg Opus) or .mp3; nullopt for any other
AUDIO2_STREAM_PUBLIC
std::optional<int> record_format_for_path(const std::string & path);

// Values for the placeholders of a file name pattern
struct RecordPatternValues
{
  std::string time;         // {time}: local time the stream started, YYYYmmdd-HHMMSS
  std::string description;  // {description}: the stream's description, made safe for a file name
  std::string uuid;         // {uuid}: first 8 hex digits of the stream's UUID
  int n = 1;                // {n}: file number
};

// Expand a file name pattern. Without {n} in the pattern, a number n above 1 is added before the
// extension (name_2.wav). A leading ~/ is the home directory.
AUDIO2_STREAM_PUBLIC
std::string expand_record_pattern(const std::string & pattern, const RecordPatternValues & values);

// A description made safe for use in a file name
AUDIO2_STREAM_PUBLIC
std::string sanitize_for_file_name(const std::string & text);

// Writes each stream (UUID) of AudioChunk messages from one topic to its own sound file. Not
// thread safe: call it from one thread (the node's executor).
class AUDIO2_STREAM_PUBLIC ChunkRecorder
{
public:
  using Clock = std::chrono::steady_clock;

  struct Options
  {
    // File name pattern; see expand_record_pattern()
    std::string pattern = "audio2_recordings/{time}_{description}.wav";
    // Most audio recorded from one stream, in seconds, over all its files. The rest of a longer
    // stream is not recorded. 0 for no limit.
    double max_seconds = 0.0;
    // Longest file, in seconds; a longer stream continues in a new file. 0 for no limit.
    double split_seconds = 0.0;
    // A stream with no chunk for this long is closed, as if it had ended
    double idle_timeout_s = 2.0;
  };

  // A file opened or closed
  struct FileEvent
  {
    std::string path;
    std::string description;
    int samplerate = 0;
    int channels = 0;
    // Frames written, when closed
    int64_t frames = 0;
    // Closed because the stream reached max_seconds; the rest of it is not recorded
    bool reached_max = false;
  };

  // Throws std::invalid_argument if the pattern's extension is not a supported format
  explicit ChunkRecorder(Options options);
  ~ChunkRecorder();
  ChunkRecorder(const ChunkRecorder &) = delete;
  ChunkRecorder & operator=(const ChunkRecorder &) = delete;

  // Record a chunk, received at now. Returns a message for a chunk that is not recorded in full
  // (cannot be decoded, a duplicate, a file that cannot be opened or written).
  std::optional<std::string> feed(
    const audio2_stream_msgs::msg::AudioChunk & chunk,
    Clock::time_point now);
  // Close the files of streams with no chunk for idle_timeout_s
  void close_idle(Clock::time_point now);
  // Close all files
  void stop();

  std::size_t open_files() const {return streams_.size();}
  const Options & options() const {return options_;}

  // Called as each file is opened and closed, for logging
  std::function<void(const FileEvent &)> on_opened;
  std::function<void(const FileEvent &)> on_closed;

  // Longest gap, in frames, filled with silence when chunks are lost
  static constexpr int64_t MAX_GAP_SECONDS = 10;

private:
  struct Stream
  {
    SndfileHandle file;
    FileEvent event;
    RecordPatternValues names;
    uint32_t last_sequence = 0;
    std::size_t chunk_frames = 0;
    Clock::time_point last_chunk;
    // Frames written over all the stream's files
    int64_t total_frames = 0;
    // Reached max_seconds: the rest of the stream is ignored
    bool finished = false;
  };
  using UuidKey = std::array<uint8_t, 16>;

  // Open the stream's next file (names.n and up); returns an error message on failure
  std::optional<std::string> open_file(Stream & stream);
  void close_file(Stream & stream);
  std::optional<std::string> write(Stream & stream, const float * samples, std::size_t frames);

  Options options_;
  int sf_format_;
  std::map<UuidKey, Stream> streams_;
};

}  // namespace audio2_stream

#endif  // AUDIO2_STREAM__CHUNKRECORDER_HPP_
