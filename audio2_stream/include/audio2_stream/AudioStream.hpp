#ifndef AUDIO2_STREAM_AUDIOSTREAM_HPP
#define AUDIO2_STREAM_AUDIOSTREAM_HPP

#include "audio2_stream/config.hpp"
#include "audio2_stream/visibility_control.hpp"
#include "audio2_stream/timestamp.hpp"
#include "audio2_stream/IAudioDeviceProxy.hpp"
#include "audio2_stream/buffer_file.hpp"
#include "audio2_stream/TtsEngineRegistry.hpp"
#include "boost/lockfree/spsc_queue.hpp"
#include <atomic>
#include <chrono>
#include <optional>
#include <thread>
#include <vector>
#include <string>
#include <cstdint>
#include <cstring>
#include <random>
#include <curl/curl.h>
#include <set>

#include "audio2_stream_msgs/msg/audio_chunk.hpp"
#include "audio2_stream_msgs/msg/stream_header.hpp"
#include "nlohmann/json.hpp"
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

typedef enum
{
  TTS_CURL,
  TTS_TEMPLATE,
  TTS_PROGRAM_WAV,
  TTS_PROGRAM_RAW
} TtsMethod;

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

class AUDIO2_STREAM_PUBLIC AudioStream
{
public:
  AudioStream(
    std::unique_ptr<AudioTerminal> source,
    std::unique_ptr<AudioTerminal> sink,
    std::string description = "",
    std::size_t queue_frames = STREAM_QUEUE_FRAMES
  )
  : shutdown_flag_(false),
    data_available_(false),
    queue_(AUDIO_QUEUE_SIZE),
    sink_(std::move(sink)),
    source_(std::move(source)),
    sink_thread_(nullptr),
    source_thread_(nullptr),
    stream_uuid_(generate_uuid()),
    description_(description),
    queue_frames_(queue_frames),
    samplerate_(0),
    channels_(0)
  {
    printf("AudioStream::AudioStream created for %s with queue frames %i\n", description_.c_str(),
      queue_frames_);
  }

  ~AudioStream()
  {
    printf("AudioStream::~AudioStream thread %zu called for %s\n",
      std::hash<std::thread::id>{}(std::this_thread::get_id()) % 10000, description_.c_str());
  }

  std::atomic<bool> shutdown_flag_;
  std::atomic<bool> data_available_;
  std::atomic<bool> shutdown_complete_{false};
    // TODO: consider making this a unique pointer to reduce copies
  boost::lockfree::spsc_queue<std::vector<uint8_t>> queue_;
  std::unique_ptr<AudioTerminal> sink_;
  std::unique_ptr<AudioTerminal> source_;
  std::unique_ptr<std::jthread> sink_thread_;
  std::unique_ptr<std::jthread> source_thread_;
  unique_identifier_msgs::msg::UUID stream_uuid_;
  std::string description_;
  int queue_frames_;
  int samplerate_;
  int channels_;
  // How this stream is handled relative to other streams (StreamHeader::HANDLE_*)
  uint8_t handle_ = audio2_stream_msgs::msg::StreamHeader::HANDLE_MIX;
  // When set, the device sink plays silence in place of this stream's audio
  std::atomic<bool> muted_{false};
  // Set once start() has launched the stream's threads
  bool started_ = false;
  // The source has ended. Set in place of the end marker when the queue is full; the sink
  // stops once it has emptied the queue.
  std::atomic<bool> end_of_stream_{false};
  // Set when the source thread has finished, or at start() if there is no source
  std::atomic<bool> source_done_{false};
  // Ids of the stream's threads, set by each thread as it starts
  std::atomic<std::thread::id> sink_thread_id_;
  std::atomic<std::thread::id> source_thread_id_;
  // Claimed by the one thread that joins the stream's threads; joined_ is set when it is done
  std::atomic<bool> join_claimed_{false};
  std::atomic<bool> joined_{false};

  // Stop the stream and wait for its threads to finish. Safe to call from any thread,
  // including the stream's own threads and several threads at once.
  void shutdown();
  void run_sink_thread();
  void run_source_thread();
  // Ask the stream to stop without waiting for its threads. The sink thread completes
  // the shutdown, after which shutdown_complete_ is set.
  void request_shutdown();
  std::optional<std::string> start();
  void process_fileh(SndfileHandle & fileh);
  // Queue all of audio_data (interleaved samples in r_format), paced to play in real time.
  // Does not push the end marker.
  void process_raw(std::vector<uint8_t> & audio_data, SfgRwFormat r_format);
  // Queue audio from the source as it is produced, for sources that deliver audio in pieces
  // of any size. data holds frames frames of interleaved samples in r_format, with channels_
  // samples per frame (fixing the stream parameters first if needed). Audio is converted to the
  // sink's format and queued in chunks of queue_frames_ frames, paced to play in real time; a
  // partial chunk is kept until more audio arrives or flush_source_audio() is called. Returns
  // an error message if the audio cannot be queued. Once the stream is shutting down, audio is
  // discarded.
  std::optional<std::string> push_source_audio(
    const void * data, std::size_t frames,
    SfgRwFormat r_format);
  // Queue the partial chunk kept by push_source_audio(), if any. Call when the source has no
  // more audio, before push_empty_to_queue().
  std::optional<std::string> flush_source_audio();
  // Set the source's samplerate and channel count, for sources that learn their format while
  // running, and fix the stream parameters. Call before the source's first audio. Returns an
  // error message if the stream cannot use the format, or if the stream parameters are
  // already fixed to a different one.
  std::optional<std::string> set_source_format(int samplerate, int channels);
  std::set<int> combine_samplerates();
  std::set<int> combine_channels();
  std::optional<std::string> merge_parms();
  std::optional<std::string> fix_parms();
  bool parms_fixed();
  // Tell the sink the stream has ended, after the audio already queued. Pushes the end marker
  // (an empty buffer), or sets end_of_stream_ if the queue has no room for it.
  void push_empty_to_queue();

private:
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
};

class AUDIO2_STREAM_PUBLIC AudioTerminal
{
public:
  AudioTerminal()
  :rw_format_(SFG_FLOAT),
    config_ranges_(std::make_unique<AudioConfigRanges>()),
    are_parms_bound_(false)
  {}

  virtual ~AudioTerminal() = default;

  SfgRwFormat rw_format_;
  std::unique_ptr<AudioConfigRanges> config_ranges_;
  bool are_parms_bound_;  // Are the config_ranges_ set?

  virtual void run(AudioStream * audio_stream) = 0;
  // Called from any thread once the stream's shutdown_flag_ is set, possibly more than once.
  // A terminal whose run() can block without checking the flag should wake it.
  virtual void on_shutdown_requested() {}
};

class AUDIO2_STREAM_PUBLIC SndFileSource : public AudioTerminal
{
public:
  SndFileSource(const std::string & file_path)
  : AudioTerminal(), file_path_(file_path) {}
  virtual ~SndFileSource() = default;
  std::optional<std::string> open();
  void run(AudioStream * audio_stream) override;
  SndfileHandle sndfileh_;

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
    device_name_(device_name),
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
  SampleFormat sample_format_;
  std::unique_ptr<IAudioDeviceProxy> proxy_;
  bool are_parms_fixed_;

  void close();
};

class AUDIO2_STREAM_PUBLIC DeviceSink : public DeviceTerminal
{
public:
  DeviceSink(
    std::string device_name,
    std::unique_ptr<IAudioDeviceProxy> proxy = nullptr
  )
  :DeviceTerminal(device_name, std::move(proxy))
  {}

  void run(AudioStream * audio_stream) override;
};

class AUDIO2_STREAM_PUBLIC DeviceSource : public DeviceTerminal
{
public:
  DeviceSource(
    std::string device_name,
    std::unique_ptr<IAudioDeviceProxy> proxy = nullptr
  )
  :DeviceTerminal(device_name, std::move(proxy))
  {}

  ~DeviceSource()
  {
    printf("DeviceSource::~DeviceSource called\n");
  }

  void run(AudioStream * audio_stream) override;
};

class AUDIO2_STREAM_PUBLIC MessageSink : public AudioTerminal
{
public:
  MessageSink(
    std::string topic,
    int sfFormat,
    rclcpp::Publisher<audio2_stream_msgs::msg::AudioChunk>::SharedPtr publisher,
    std::string description,
    uint8_t handle = audio2_stream_msgs::msg::StreamHeader::HANDLE_MIX
  )
  : AudioTerminal(),
    topic_(topic),
    sfFormat_(sfFormat),
    publisher_(publisher),
    description_(description),
    handle_(handle)
  {
    // Chunks are encoded at whatever samplerate and channel count the stream uses,
    // so the default config ranges apply.
    are_parms_bound_ = true;
  }

  ~MessageSink()
  {
    printf("MessageSink::~MessageSink called\n");
  }

  void run(AudioStream * audio_stream) override;

protected:
  std::string topic_;
  int sfFormat_;
  rclcpp::Publisher<audio2_stream_msgs::msg::AudioChunk>::SharedPtr publisher_;
  std::string description_;
  uint8_t handle_;
};

class AUDIO2_STREAM_PUBLIC MessageSource : public AudioTerminal
{
public:
  MessageSource(std::string topic)
  :AudioTerminal(), topic_(topic)
  {
    printf("MessageSource::MessageSource created for topic %s\n", topic.c_str());
  }

  ~MessageSource()
  {
    printf("MessageSource::~MessageSource called\n");
  }

  void run(AudioStream * audio_stream) override;
  void callback(
    const audio2_stream_msgs::msg::AudioChunk::SharedPtr msg,
    AudioStream * audio_stream);

protected:
  std::string topic_;
};

class AUDIO2_STREAM_PUBLIC TtsSource : public AudioTerminal
{
public:
  TtsSource(
    const std::string & name,
    const std::string & text,
    const std::string & voice,
    const std::string & model,
    const std::string & tts_format
  )
  : AudioTerminal(),
    name_(name),
    text_(text),
    voice_(voice),
    model_(model),
    tts_format_(tts_format)
  {}

  // A source that synthesizes with an engine from the TtsEngineRegistry
  TtsSource(audio2_stream::TtsParams params, std::shared_ptr<audio2_stream::TtsEngineSlot> slot)
  : AudioTerminal(),
    name_(slot->name()),
    text_(params.text),
    voice_(params.voice),
    model_(params.model),
    tts_format_(params.format),
    slot_(std::move(slot))
  {}

  virtual ~TtsSource() = default;

  void run(AudioStream * audio_stream) override;
  void on_shutdown_requested() override;
  std::optional<std::string> fetch_tts_template(std::vector<uint8_t> & audio_data);
  std::optional<std::string> fetch_tts_program(std::vector<uint8_t> & audio_data);
  std::optional<std::string> open();

protected:
  std::string name_;
  std::string text_;
  std::string voice_;
  std::string model_;
  std::string tts_format_;
  std::string url_;
  TtsMethod tts_method_;
  nlohmann::json template_rendered_json_;
  // The engine, or nullptr for the built-in providers and templates
  std::shared_ptr<audio2_stream::TtsEngineSlot> slot_;

  // Synthesize with slot_'s engine
  void run_engine(AudioStream * audio_stream);
  // Synthesize with a built-in provider or a template
  void run_builtin(AudioStream * audio_stream);


};

#endif // AUDIO2_STREAM_AUDIOSTREAM_HPP
