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

#ifndef AUDIO2_STREAM__AUDIOSTREAM_HPP_
#define AUDIO2_STREAM__AUDIOSTREAM_HPP_

#include <atomic>
#include <chrono>
#include <optional>
#include <thread>
#include <utility>
#include <vector>
#include <string>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <random>
#include <set>

#include "audio2_stream/config.hpp"
#include "audio2_stream/visibility_control.hpp"
#include "audio2_stream/timestamp.hpp"
#include "audio2_stream/IAudioDeviceProxy.hpp"
#include "audio2_stream/logging.hpp"
#include "audio2_stream/buffer_file.hpp"
#include "audio2_stream/ChunkEvent.hpp"
#include "audio2_stream/chunk_codec.hpp"
#include "audio2_stream/TtsEngineRegistry.hpp"
#include "audio2_stream/EchoCanceller.hpp"
#include "audio2_stream/EchoReference.hpp"
#include "boost/lockfree/spsc_queue.hpp"
#include "audio2_stream_msgs/msg/audio_chunk.hpp"
#include "audio2_stream_msgs/msg/stream_header.hpp"
#include "rclcpp/rclcpp.hpp"
#include "unique_identifier_msgs/msg/uuid.hpp"

// Random (version 4) UUID, per RFC 9562. Bytes come straight from std::random_device
// (OS entropy on glibc and MSVC), giving the full 122 random bits.
inline unique_identifier_msgs::msg::UUID generate_uuid()
{
  unique_identifier_msgs::msg::UUID uuid;
  std::random_device rd;
  for (std::size_t i = 0; i < uuid.uuid.size(); i += sizeof(uint32_t)) {
    uint32_t r = rd();
    std::memcpy(&uuid.uuid[i], &r, sizeof(r));
  }
  uuid.uuid[6] = (uuid.uuid[6] & 0x0F) | 0x40;  // version 4
  uuid.uuid[8] = (uuid.uuid[8] & 0x3F) | 0x80;  // RFC 9562 variant
  return uuid;
}

class AudioConfigRanges
{
public:
  AudioConfigRanges()
  {
    // Sample rate values
    samplerate_values.insert(8000);
    samplerate_values.insert(16000);
    samplerate_values.insert(22050);
    samplerate_values.insert(24000);
    samplerate_values.insert(32000);
    samplerate_values.insert(44100);
    samplerate_values.insert(48000);
    samplerate_values.insert(96000);
    samplerate_values.insert(192000);

    // Channel values
    channel_values.insert(1);  // Mono
    channel_values.insert(2);  // Stereo

    // Format values
    format_values.insert(SfgRwFormat::SFG_BYTE);
    format_values.insert(SfgRwFormat::SFG_SHORT);
    format_values.insert(SfgRwFormat::SFG_INT);
    format_values.insert(SfgRwFormat::SFG_FLOAT);
    format_values.insert(SfgRwFormat::SFG_DOUBLE);
  }

  std::set<int> samplerate_values;
  std::set<int> channel_values;
  std::set<SfgRwFormat> format_values;
};

// Forward declaration
class AudioTerminal;

// What identifies a stream, and its chunk size, fixed when the stream is created
struct StreamOptions
{
  // For log messages
  std::string description{};
  // Frames per chunk of the stream's queue
  std::size_t queue_frames = STREAM_QUEUE_FRAMES;
  // The stream's UUID; a random one if not given
  std::optional<unique_identifier_msgs::msg::UUID> uuid = std::nullopt;
  // How the stream is handled relative to other streams (StreamHeader::HANDLE_*)
  uint8_t handle = audio2_stream_msgs::msg::StreamHeader::HANDLE_MIX;
};

class AUDIO2_STREAM_PUBLIC AudioStream
{
public:
  AudioStream(
    std::unique_ptr<AudioTerminal> source,
    std::unique_ptr<AudioTerminal> sink,
    StreamOptions options)
  : shutdown_flag_(false),
    data_available_(false),
    chunks_(AUDIO_QUEUE_SIZE),
    queue_(AUDIO_QUEUE_SIZE),
    free_(AUDIO_QUEUE_SIZE),
    sink_(std::move(sink)),
    source_(std::move(source)),
    queue_frames_(static_cast<int>(options.queue_frames)),
    samplerate_(0),
    channels_(0),
    stream_uuid_(options.uuid ? *options.uuid : generate_uuid()),
    description_(std::move(options.description)),
    handle_(options.handle)
  {
    for (std::size_t i = 0; i < chunks_.size(); ++i) {
      free_.push(static_cast<ChunkIndex>(i));
    }
    RCLCPP_DEBUG(audio2_stream::logging::stream(), "Created stream <%s> with %d frames per chunk",
      description_.c_str(), queue_frames_);
  }

  AudioStream(
    std::unique_ptr<AudioTerminal> source,
    std::unique_ptr<AudioTerminal> sink,
    std::string description = "",
    std::size_t queue_frames = STREAM_QUEUE_FRAMES)
  : AudioStream(
      std::move(source), std::move(sink),
      StreamOptions{.description = std::move(description), .queue_frames = queue_frames})
  {
  }

  // Stops the stream if it is still running, and waits for its threads, which use the stream's
  // members until they end. Without this, members would be destroyed while a thread could still
  // use them.
  ~AudioStream()
  {
    RCLCPP_DEBUG(audio2_stream::logging::stream(), "Destroying stream <%s>", description_.c_str());
    if (sink_thread_ || source_thread_) {
      shutdown();
    }
  }

  AudioStream(const AudioStream &) = delete;
  AudioStream & operator=(const AudioStream &) = delete;

  const unique_identifier_msgs::msg::UUID & uuid() const {return stream_uuid_;}
  const std::string & description() const {return description_;}
  // How this stream is handled relative to other streams (StreamHeader::HANDLE_*)
  uint8_t handle() const {return handle_;}

  // The stream's state, safe to read from any thread. Only the stream changes it.
  // Shutdown has been requested (request_shutdown() or shutdown()), or the stream has ended
  bool stopping() const {return shutdown_flag_.load();}
  // The stream has shut down, and its threads are done
  bool finished() const {return shutdown_complete_.load();}
  // The source thread has finished, or the stream has no source
  bool source_done() const {return source_done_.load();}
  // The sink thread has finished. A sink that does not shut the stream down itself
  // (MessageSink) leaves finished() false; its owner calls shutdown() to finish.
  bool sink_done() const {return sink_done_.load();}
  // Why the stream failed to play its audio to the end, if it did: the first error its source or
  // sink reported. Errors after a stop is requested are not recorded. Safe from any thread.
  std::optional<std::string> error() const;
  // For the stream's terminals: log an error and record it, if it is the first, for error()
  void report_error(const std::string & error);
  // Frames dropped because the queue was full, for diagnostics. Safe from any thread.
  uint64_t dropped_frames() const {return dropped_frames_.load(std::memory_order_relaxed);}
  // Count frames dropped because the queue was full
  void count_dropped(uint64_t frames)
  {
    dropped_frames_.fetch_add(frames, std::memory_order_relaxed);
  }

  // When set, the device sink plays silence in place of this stream's audio
  bool muted() const {return muted_.load();}
  void set_muted(bool muted) {muted_.store(muted);}

  // Whether the stream has a source. A stream without one is fed by its owner, with
  // feed_chunk().
  bool has_source() const;
  // The file the stream's source plays, if it is a SndFileSource
  std::optional<std::string> file_path() const;
  // How many more chunks the stream's queue can take now
  std::size_t queue_room() const;
  // Queue the audio of a chunk, for a stream without a source, as it arrives. The chunk's
  // audio is queued without waiting: if the queue is full, the rest is dropped. The end of the
  // stream (chunk.end) ends it after the audio already queued.
  void feed_chunk(const audio2_stream::ChunkEvent & chunk);

  // The stream parameters: zero until they are fixed (fix_parms()), except queue_frames()
  int samplerate() const {return samplerate_;}
  int channels() const {return channels_;}
  // Frames per queued chunk
  int queue_frames() const {return queue_frames_;}

  // For terminals and calls that block: the flag behind stopping(), to wait on or poll
  const std::atomic<bool> & stop_flag() const {return shutdown_flag_;}

  // For the stream's source (or whatever feeds the stream): queue a chunk of audio in the
  // sink's format and wake the sink. Returns false, dropping the chunk, if the queue is full.
  // The chunk is copied into one of the stream's buffers, which are reused, so this allocates
  // only while a buffer is smaller than the chunk (see reserve_chunks()).
  bool push_chunk(const std::vector<uint8_t> & chunk);
  // For the stream's source, before it queues its first chunk: make every one of the stream's
  // chunk buffers hold bytes bytes, so that queuing chunks no larger never allocates. Does
  // nothing once a chunk has been queued, since the sink may then hold buffers.
  void reserve_chunks(std::size_t bytes);

  // For the stream's sink: wait until a chunk has been queued, the stream has ended or
  // shutdown has been requested, since the last wait.
  void wait_for_data();
  // Take the next queued chunk, if there is one. An empty chunk marks the end of the stream.
  // The chunk is copied into chunk, which allocates only if chunk's capacity is too small, so
  // a sink that keeps one vector for its chunks does not allocate once it has grown.
  bool pop_chunk(std::vector<uint8_t> & chunk);
  // How many chunks are queued
  std::size_t queued_chunks() const;
  // The source has ended with the queue full, so without an end marker: the sink stops once
  // it has emptied the queue.
  bool end_of_stream() const {return end_of_stream_.load();}

  // Stop the stream and wait for its threads to finish. Safe to call from any thread,
  // including the stream's own threads and several threads at once.
  void shutdown();
  // Ask the stream to stop without waiting for its threads. The sink thread completes
  // the shutdown, after which finished() is true.
  void request_shutdown();
  std::optional<std::string> start();
  // Queue the file's audio, paced to play in real time. With loop, play it over and over until
  // shutdown is requested, crossfading its end into its start (LOOP_CROSSFADE_MS).
  void process_fileh(SndfileHandle & fileh, bool loop = false);
  // Queue audio from the source as it is produced, for sources that deliver audio in pieces
  // of any size. data holds frames frames of interleaved samples in r_format, with channels()
  // samples per frame (fixing the stream parameters first if needed). Audio is converted to the
  // sink's format and queued in chunks of queue_frames() frames, paced to play in real time; a
  // partial chunk is kept until more audio arrives or flush_source_audio() is called. Returns
  // an error message if the audio cannot be queued. Once the stream is shutting down, audio is
  // discarded.
  std::optional<std::string> push_source_audio(
    const void * data, std::size_t frames,
    SfgRwFormat r_format);
  // Queue the partial chunk kept by push_source_audio(), if any. Call when the source has no
  // more audio, before end_stream().
  std::optional<std::string> flush_source_audio();
  // Set the source's samplerate and channel count, for sources that learn their format while
  // running, and fix the stream parameters. Call before the source's first audio. Returns an
  // error message if the stream cannot use the format, or if the stream parameters are
  // already fixed to a different one.
  std::optional<std::string> set_source_format(int samplerate, int channels);
  std::optional<std::string> fix_parms();
  bool parms_fixed();
  // Tell the sink the stream has ended, after the audio already queued. Pushes the end marker
  // (an empty buffer), or sets end_of_stream() if the queue has no room for it.
  void end_stream();

private:
  // Tests reach the stream's internals through this, defined in the tests
  friend struct AudioStreamTestAccess;

  std::atomic<bool> shutdown_flag_;
  std::atomic<bool> data_available_;
  // Chunks travel from the source to the sink in buffers that are reused, so that queuing one
  // does not allocate, nor taking one off free memory on the sink's thread. The queues carry
  // the buffers' indices: a buffer is in free_ (the producer may fill it), in queue_ (queued
  // for the sink), or held by push or pop while it copies.
  using ChunkIndex = uint16_t;
  static_assert(AUDIO_QUEUE_SIZE <= 65536, "chunk indices must fit ChunkIndex");
  std::vector<std::vector<uint8_t>> chunks_;
  boost::lockfree::spsc_queue<ChunkIndex> queue_;  // filled, oldest first
  boost::lockfree::spsc_queue<ChunkIndex> free_;   // empty, for the producer
  // The producer's: whether it has queued a chunk, after which reserve_chunks() does nothing
  bool chunk_queued_ = false;
  std::unique_ptr<AudioTerminal> sink_;
  std::unique_ptr<AudioTerminal> source_;
  std::atomic<uint64_t> dropped_frames_{0};
  int queue_frames_;
  int samplerate_;
  int channels_;
  // The source has ended. Set in place of the end marker when the queue is full; the sink
  // stops once it has emptied the queue.
  std::atomic<bool> end_of_stream_{false};

  const unique_identifier_msgs::msg::UUID stream_uuid_;
  const std::string description_;
  mutable std::mutex error_mutex_;
  std::optional<std::string> error_;  // guarded by error_mutex_
  const uint8_t handle_;
  std::atomic<bool> shutdown_complete_{false};
  // Set when the source thread has finished, or at start() if there is no source
  std::atomic<bool> source_done_{false};
  // Set when the sink thread has finished
  std::atomic<bool> sink_done_{false};
  std::atomic<bool> muted_{false};

  // Copy size bytes into a free buffer and queue it, without waking the sink. Returns false if
  // there is no free buffer (the queue is full).
  bool enqueue(const uint8_t * data, std::size_t size);
  void run_sink_thread();
  void run_source_thread();
  // The sample rates and channel counts both terminals accept, and the stream parameters
  // chosen from them
  std::set<int> combine_samplerates();
  std::set<int> combine_channels();
  std::optional<std::string> merge_parms();
  // Play fileh over and over until shutdown is requested, crossfading its end into its start
  void loop_fileh(SndfileHandle & fileh);
  // Convert samples samples in r_format to the sink's format, queue them and wait until
  // they are due, so that the source runs no faster than real time
  std::optional<std::string> push_source_chunk(
    const uint8_t * data, int samples,
    SfgRwFormat r_format);

  // Source audio kept by push_source_audio() until it fills a chunk, in source_pending_format_
  std::vector<uint8_t> source_pending_;
  SfgRwFormat source_pending_format_ = SFG_SHORT;
  // When the next chunk of source audio is due; unset until the first chunk is queued
  std::optional<std::chrono::steady_clock::time_point> source_next_time_;
  // Ids of the stream's threads, set by each thread as it starts
  std::atomic<std::thread::id> sink_thread_id_;
  std::atomic<std::thread::id> source_thread_id_;
  // Claimed by the one thread that joins the stream's threads; joined_ is set when it is done
  std::atomic<bool> join_claimed_{false};
  std::atomic<bool> joined_{false};
  // Declared last, though the destructor's shutdown() joins them before any member is
  // destroyed
  std::unique_ptr<std::jthread> sink_thread_;
  std::unique_ptr<std::jthread> source_thread_;
};

class AUDIO2_STREAM_PUBLIC AudioTerminal
{
public:
  AudioTerminal()
  :rw_format_(SFG_RW_FORMAT),
    config_ranges_(std::make_unique<AudioConfigRanges>()),
    are_parms_bound_(false)
  {}

  virtual ~AudioTerminal() = default;

  SfgRwFormat rw_format_;
  std::unique_ptr<AudioConfigRanges> config_ranges_;
  bool are_parms_bound_;  // Are the config_ranges_ set?

  virtual void run(AudioStream * audio_stream) = 0;
  // Called from any thread once the stream is stopping(), possibly more than once.
  // A terminal whose run() can block without checking the flag should wake it.
  virtual void on_shutdown_requested() {}
};

class AUDIO2_STREAM_PUBLIC SndFileSource : public AudioTerminal
{
public:
  explicit SndFileSource(const std::string & file_path)
  : AudioTerminal(), file_path_(file_path) {}
  ~SndFileSource() override = default;
  std::optional<std::string> open();
  void run(AudioStream * audio_stream) override;
  const std::string & file_path() const {return file_path_;}
  SndfileHandle sndfileh_;
  // Play the file in a loop until the stream is shut down
  bool loop_ = false;

protected:
  std::string file_path_;
};

// An audio device endpoint, using the platform backend through IAudioDeviceProxy
class AUDIO2_STREAM_PUBLIC DeviceTerminal : public AudioTerminal
{
public:
  DeviceTerminal(
    std::string device_name,
    std::unique_ptr<IAudioDeviceProxy> proxy = nullptr
  )
  : AudioTerminal(),
    device_name_(std::move(device_name)),
    sample_format_(DEFAULT_SAMPLE_FORMAT),
    proxy_(std::move(proxy)),
    are_parms_fixed_(false)
  {
     // We assume that the device backend converts any samplerate or channel count
     // (ALSA plug/default devices, WASAPI auto-conversion).
    are_parms_bound_ = true;
  }

  std::optional<std::string> open(AudioDirection direction, AudioStream * audio_stream);

  std::string device_name_;
  // The device's sample format, once open() has opened it. The stream's audio is always float;
  // a device that cannot take float gets its audio converted to this format.
  SampleFormat sample_format_;
  std::unique_ptr<IAudioDeviceProxy> proxy_;
  bool are_parms_fixed_;
  // The device's period, in milliseconds, converted to frames at the stream's sample rate when
  // the device opens. 0 asks for DEVICE_PERIOD_SIZE frames, whatever the rate.
  double period_ms_ = DEVICE_PERIOD_MS;
  // The device's buffer, in periods
  int buffer_periods_ = DEVICE_BUFFER_PERIODS;

  void close();

protected:
  // sample_format_ as a format to convert the stream's audio (SFG_RW_FORMAT) to and from; set by
  // open()
  SfgRwFormat device_rw_format_ = SFG_RW_FORMAT;
  // Audio in the device's format, when it is not float
  std::vector<uint8_t> device_buffer_;
  // The device's buffer and period as opened, in frames
  unsigned long buffer_frames_ = DEVICE_BUFFER_SIZE;
  unsigned long period_frames_ = DEVICE_PERIOD_SIZE;
  // period_frames_ in seconds at samplerate, for an echo reference cursor
  double period_seconds(int samplerate) const
  {
    return samplerate > 0 ? static_cast<double>(period_frames_) / samplerate : 0.0;
  }
};

class AUDIO2_STREAM_PUBLIC DeviceSink : public DeviceTerminal
{
public:
  DeviceSink(
    std::string device_name,
    std::unique_ptr<IAudioDeviceProxy> proxy = nullptr
  )
  :DeviceTerminal(std::move(device_name), std::move(proxy))
  {}

  void run(AudioStream * audio_stream) override;

  // Also add the audio played to reference, for echo cancellation. Call before the stream
  // starts.
  void set_echo_reference(std::shared_ptr<audio2_stream::EchoReference> reference);

private:
  // End the stream's sound with a fade instead of a step to silence. If stopped, the next
  // queued chunk is faded out; otherwise, or if none is queued, the last frame written is.
  void fade_out(AudioStream * audio_stream, bool stopped);
  // Write samples samples of float audio to the device, converted to its format. Returns the
  // number of samples written, or a negative error code.
  int write_float(const float * data, int samples, int channels);
  // Add samples samples just written to the device to the echo reference, if there is one
  void tap_echo_reference(AudioStream * audio_stream, const float * data, int samples);
  // The last frame written to the device, for fade_out(); empty until a frame is written
  std::vector<float> last_frame_;
  // The chunk being played, kept so its capacity is reused rather than reallocated per chunk
  std::vector<uint8_t> chunk_;
  std::unique_ptr<audio2_stream::EchoReferenceTap> echo_tap_;
};

class AUDIO2_STREAM_PUBLIC DeviceSource : public DeviceTerminal
{
public:
  DeviceSource(
    std::string device_name,
    std::unique_ptr<IAudioDeviceProxy> proxy = nullptr
  )
  :DeviceTerminal(std::move(device_name), std::move(proxy))
  {}

  void run(AudioStream * audio_stream) override;

  // Remove the echo of reference (the audio this process plays) from the captured audio.
  // options.samplerate must be the reference's samplerate, and the stream must capture at that
  // rate with options.channels channels. delay_ms: how much later than its timestamp the
  // reference is heard, beyond what the device reports (see doc/Nodes/audio2_node.md). Call
  // before the stream starts. Returns an error message if the canceller cannot be made.
  std::optional<std::string> set_echo_canceller(
    std::shared_ptr<audio2_stream::EchoReference> reference,
    const audio2_stream::EchoCanceller::Options & options,
    double delay_ms = 0.0);

  // Also queue a copy of the captured audio, before echo cancellation, to raw_stream: a stream
  // with no source, such as one with a MessageSink. With echo cancellation the copy is delayed
  // as much as the cancelled audio, so the two stay aligned. raw_stream gets the end marker when
  // capture stops, and must outlive this source's thread. Call before the stream starts.
  void set_raw_output(AudioStream * raw_stream) {raw_output_.stream = raw_stream;}
  // Also queue the echo reference, as given to the echo canceller with each chunk (mono), to
  // reference_stream, aligned with the cancelled audio as the raw output is. For checking the
  // reference's timing: its echo should appear in the raw audio up to echo_tail_ms later.
  void set_reference_output(AudioStream * reference_stream)
  {
    reference_output_.stream = reference_stream;
  }
  // Whether set_echo_canceller() has set a canceller
  bool echo_cancelling() const {return echo_canceller_ != nullptr;}

private:
  // Cancel the echo in frames frames just read from the device, in place
  void cancel_echo(AudioStream * audio_stream, float * data, std::size_t frames);
  // A stream that gets a copy of audio from the capture, delayed to match the echo canceller
  struct CopyOutput
  {
    AudioStream * stream = nullptr;
    // Audio not yet queued, delaying it as much as the canceller delays its output
    std::vector<float> delay;
    bool primed = false;
    // The chunk being queued, kept so its capacity is reused rather than reallocated per chunk
    std::vector<uint8_t> chunk;
  };
  // Queue frames frames of audio with channels channels to output
  void push_copy(
    CopyOutput & output, AudioStream * audio_stream, const float * data,
    std::size_t frames, int channels);
  // Warn if the microphone clips, which keeps echo cancellation from working
  void check_clipping(AudioStream * audio_stream, const float * data, std::size_t samples);

  CopyOutput raw_output_;
  CopyOutput reference_output_;
  // Samples, and samples at full scale, since the last clipping check
  std::size_t clip_samples_ = 0;
  std::size_t clip_count_ = 0;

  std::shared_ptr<audio2_stream::EchoReference> echo_reference_;
  std::unique_ptr<audio2_stream::EchoCanceller> echo_canceller_;
  audio2_stream::EchoReferenceCursor echo_cursor_;
  double echo_delay_ms_ = 0.0;
  std::vector<float> echo_reference_buffer_;
};

class AUDIO2_STREAM_PUBLIC MessageSink : public AudioTerminal
{
public:
  // encoding: how the audio of the chunks is encoded (StreamHeader.encoding). frame_id: the
  // chunks' header.frame_id, such as the microphone's frame
  MessageSink(
    std::string topic,
    audio2_stream::ChunkEncoding encoding,
    rclcpp::Publisher<audio2_stream_msgs::msg::AudioChunk>::SharedPtr publisher,
    std::string description,
    uint8_t handle = audio2_stream_msgs::msg::StreamHeader::HANDLE_MIX,
    rclcpp::Clock::SharedPtr clock = nullptr,
    std::string frame_id = ""
  )
  : AudioTerminal(),
    topic_(std::move(topic)),
    encoding_(encoding),
    publisher_(std::move(publisher)),
    description_(std::move(description)),
    handle_(handle),
    clock_(std::move(clock)),
    frame_id_(std::move(frame_id))
  {
    // Chunks are encoded at whatever samplerate and channel count the stream uses,
    // so the default config ranges apply.
    are_parms_bound_ = true;
  }

  void run(AudioStream * audio_stream) override;

protected:
  // The time to stamp a chunk with: clock_'s, or the system time if there is none
  rclcpp::Time now() const;

  std::string topic_;
  audio2_stream::ChunkEncoding encoding_;
  rclcpp::Publisher<audio2_stream_msgs::msg::AudioChunk>::SharedPtr publisher_;
  std::string description_;
  uint8_t handle_;
  // The clock that stamps chunks (AudioChunk.header.stamp), normally the node's, so that
  // with use_sim_time they have simulated time; nullptr for the system time
  rclcpp::Clock::SharedPtr clock_;
  std::string frame_id_;
};

// A source that speaks text with a text-to-speech engine from the TtsEngineRegistry
class AUDIO2_STREAM_PUBLIC TtsSource : public AudioTerminal
{
public:
  TtsSource(audio2_stream::TtsParams params, std::shared_ptr<audio2_stream::TtsEngineSlot> slot)
  : AudioTerminal(),
    params_(std::move(params)),
    slot_(std::move(slot))
  {}

  ~TtsSource() override = default;

  void run(AudioStream * audio_stream) override;
  void on_shutdown_requested() override;

protected:
  audio2_stream::TtsParams params_;
  std::shared_ptr<audio2_stream::TtsEngineSlot> slot_;
};

#endif  // AUDIO2_STREAM__AUDIOSTREAM_HPP_
