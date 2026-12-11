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

#include "audio2_stream/SttStream.hpp"

#include <speex/speex_resampler.h>

#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <deque>
#include <exception>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

#include "audio2_stream/ChunkRecorder.hpp"
#include "audio2_stream/logging.hpp"

namespace audio2_stream
{

namespace
{

const rclcpp::Logger & stt_logger()
{
  static const rclcpp::Logger logger = rclcpp::get_logger("audio2_stream.stt");
  return logger;
}

// Speex resampler quality, 0 (fastest) to 10 (best)
constexpr int RESAMPLER_QUALITY = 5;

// Converts audio of any rate and channel count to an engine's input format
class Converter
{
public:
  explicit Converter(SttInputFormat format)
  : format_(format) {}

  ~Converter()
  {
    if (resampler_) {
      speex_resampler_destroy(resampler_);
    }
  }

  Converter(const Converter &) = delete;
  Converter & operator=(const Converter &) = delete;

  // Convert frames frames of interleaved audio; the result is in out (replaced)
  void convert(
    const float * samples, std::size_t frames, int samplerate, int channels,
    std::vector<float> & out)
  {
    const int out_channels = format_.channels;
    mixed_.resize(frames * out_channels);
    for (std::size_t f = 0; f < frames; ++f) {
      const float * in = samples + f * channels;
      float * o = mixed_.data() + f * out_channels;
      if (out_channels == 1 && channels > 1) {
        float sum = 0.0f;
        for (int c = 0; c < channels; ++c) {
          sum += in[c];
        }
        o[0] = sum / static_cast<float>(channels);
      } else {
        // The same channels, the first of more, or mono copied to each
        for (int c = 0; c < out_channels; ++c) {
          o[c] = in[c % channels];
        }
      }
    }

    if (samplerate == format_.samplerate) {
      out.swap(mixed_);
      return;
    }
    if (samplerate != resampler_rate_) {
      if (resampler_) {
        speex_resampler_destroy(resampler_);
        resampler_ = nullptr;
      }
      int err = 0;
      resampler_ = speex_resampler_init(static_cast<spx_uint32_t>(out_channels),
          static_cast<spx_uint32_t>(samplerate), static_cast<spx_uint32_t>(format_.samplerate),
          RESAMPLER_QUALITY, &err);
      if (!resampler_) {
        throw std::runtime_error(std::string("cannot create resampler: ") +
                speex_resampler_strerror(err));
      }
      resampler_rate_ = samplerate;
    }
    resample(mixed_.data(), frames, out);
  }

  // The audio the resampler still holds, pushed out with silence
  void flush(std::vector<float> & out)
  {
    out.clear();
    if (!resampler_) {
      return;
    }
    const auto latency = static_cast<std::size_t>(speex_resampler_get_input_latency(resampler_));
    std::vector<float> silence(latency * format_.channels, 0.0f);
    resample(silence.data(), latency, out);
  }

private:
  void resample(const float * in, std::size_t frames, std::vector<float> & out)
  {
    const auto out_capacity = frames * format_.samplerate / resampler_rate_ + 64;
    out.resize(out_capacity * format_.channels);
    std::size_t in_done = 0;
    std::size_t out_done = 0;
    while (in_done < frames && out_done < out_capacity) {
      auto in_len = static_cast<spx_uint32_t>(frames - in_done);
      auto out_len = static_cast<spx_uint32_t>(out_capacity - out_done);
      speex_resampler_process_interleaved_float(resampler_,
        in + in_done * format_.channels, &in_len,
        out.data() + out_done * format_.channels, &out_len);
      if (in_len == 0 && out_len == 0) {
        break;
      }
      in_done += in_len;
      out_done += out_len;
    }
    out.resize(out_done * format_.channels);
  }

  SttInputFormat format_;
  SpeexResamplerState * resampler_ = nullptr;
  int resampler_rate_ = 0;
  std::vector<float> mixed_;
};

// Audio waiting for the engine, as decoded from chunks
struct Item
{
  int samplerate = 0;
  int channels = 0;
  std::vector<float> samples;

  std::size_t frames() const
  {
    return channels > 0 ? samples.size() / static_cast<std::size_t>(channels) : 0;
  }
};

}  // namespace

struct SttStream::Impl
{
  std::shared_ptr<SttEngineSlot> slot;
  SttParams params;
  ResultCallback on_result;
  Options options;

  // Shared with the stream's thread
  std::atomic<bool> stop{false};
  std::atomic<bool> done{false};
  std::mutex mutex;
  std::condition_variable changed;
  std::deque<Item> queue;
  double queued_seconds = 0.0;
  bool finishing = false;
  // Set once, before the first item is queued
  rclcpp::Time start_time;
  std::optional<std::string> error;

  // The caller's thread only
  bool started = false;
  uint32_t last_sequence = 0;
  std::size_t chunk_frames = 0;
  int last_samplerate = 0;
  int last_channels = 0;
  Clock::time_point last_chunk;
  // Audio dropped since the last warning about it
  bool dropping = false;

  std::thread thread;

  // Queue an item. Returns false if the queue is full.
  bool push(Item item)
  {
    const double seconds = static_cast<double>(item.frames()) / item.samplerate;
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (queued_seconds + seconds > options.max_queued_seconds) {
        return false;
      }
      queued_seconds += seconds;
      queue.push_back(std::move(item));
    }
    changed.notify_all();
    return true;
  }

  void fail(const std::string & message)
  {
    RCLCPP_ERROR(stt_logger(), "Speech-to-text of <%s> with %s failed: %s",
      params.description.c_str(), slot->name().c_str(), message.c_str());
    std::lock_guard<std::mutex> lock(mutex);
    error = message;
  }

  void run()
  {
    try {
      run_session();
    } catch (const std::exception & e) {
      fail(e.what());
    } catch (...) {
      fail("unknown exception");
    }
    {
      std::lock_guard<std::mutex> lock(mutex);
      done = true;
      queue.clear();
    }
    changed.notify_all();
  }

  void run_session()
  {
    if (auto err = slot->ensure_ready(stop)) {
      if (!stop) {
        fail(*err);
      }
      return;
    }
    SttEngineSlot::Use use(*slot, stop);
    if (!use) {
      return;  // Stopped while waiting for another stream to finish with the engine
    }
    SttEngine & engine = slot->engine();
    const SttInputFormat format = engine.input_format();
    if (format.samplerate <= 0 || format.channels <= 0) {
      fail("the engine's input format is not valid");
      return;
    }
    const rclcpp::Time base = start_time;
    auto deliver = [this, base](const SttTranscript & transcript) {
        const auto start = base + rclcpp::Duration::from_seconds(transcript.start_seconds);
        const auto end = base + rclcpp::Duration::from_seconds(transcript.end_seconds);
        on_result(transcript, start, end);
      };
    std::string error_message;
    std::unique_ptr<SttSession> session = engine.start(params, deliver, stop, error_message);
    if (!session) {
      fail(error_message.empty() ? std::string("the session could not be started") :
        error_message);
      return;
    }
    RCLCPP_INFO(stt_logger(), "Transcribing <%s> with %s", params.description.c_str(),
      slot->name().c_str());

    Converter converter(format);
    std::vector<float> converted;
    // All the audio waiting is fed at once. An engine that falls behind, waiting on a
    // transcription, then sees the speech it has missed in one piece: it gives one partial
    // result for it rather than one per chunk, and finds where the speech ended without first
    // transcribing each partial on the way.
    std::deque<Item> taken;
    std::vector<float> block;
    for (;; ) {
      {
        std::unique_lock<std::mutex> lock(mutex);
        changed.wait(lock, [this] {return stop || !queue.empty() || finishing;});
        if (stop) {
          return;  // Abandoned
        }
        if (queue.empty()) {
          break;  // Finishing, and all the audio has been fed
        }
        taken.swap(queue);
        queued_seconds = 0.0;
      }
      block.clear();
      for (const auto & item : taken) {
        converter.convert(item.samples.data(), item.frames(), item.samplerate, item.channels,
          converted);
        block.insert(block.end(), converted.begin(), converted.end());
      }
      taken.clear();
      if (auto err = feed(*session, block, format.channels)) {
        fail(*err);
        return;
      }
    }
    converter.flush(converted);
    if (auto err = feed(*session, converted, format.channels)) {
      fail(*err);
      return;
    }
    if (auto err = session->finish()) {
      fail(*err);
      return;
    }
    RCLCPP_INFO(stt_logger(), "Finished transcribing <%s>", params.description.c_str());
  }

  static std::optional<std::string> feed(
    SttSession & session, const std::vector<float> & samples, int channels)
  {
    const std::size_t frames = samples.size() / static_cast<std::size_t>(channels);
    if (frames == 0) {
      return std::nullopt;
    }
    return session.feed(samples.data(), frames);
  }
};

SttStream::SttStream(
  std::shared_ptr<SttEngineSlot> slot, SttParams params, ResultCallback on_result,
  Options options)
: impl_(std::make_unique<Impl>())
{
  impl_->slot = std::move(slot);
  impl_->params = std::move(params);
  impl_->on_result = std::move(on_result);
  impl_->options = options;
  impl_->last_chunk = Clock::now();
}

SttStream::~SttStream()
{
  stop();
  if (impl_->thread.joinable()) {
    impl_->thread.join();
  }
}

std::optional<std::string> SttStream::feed(
  const audio2_stream_msgs::msg::AudioChunk & chunk,
  Clock::time_point now)
{
  Impl & s = *impl_;
  s.last_chunk = now;
  if (chunk.header.sequence == audio2_stream_msgs::msg::StreamHeader::SEQUENCE_EOS) {
    finish();
    return std::nullopt;
  }
  if (s.done) {
    return std::nullopt;
  }
  if (s.started && chunk.header.sequence <= s.last_sequence) {
    return "chunk " + std::to_string(chunk.header.sequence) + " of <" + s.params.description +
           "> is out of order or repeated; not used";
  }

  DecodedAudio audio;
  if (auto err = decode_chunk_audio(chunk.data, audio)) {
    return "cannot decode chunk " + std::to_string(chunk.header.sequence) + ": " + *err;
  }
  if (audio.samplerate <= 0 || audio.channels <= 0) {
    return "chunk " + std::to_string(chunk.header.sequence) + " has no audio format";
  }

  std::optional<std::string> result;
  if (!s.started) {
    s.started = true;
    {
      std::lock_guard<std::mutex> lock(s.mutex);
      s.start_time = rclcpp::Time(chunk.header.chunk_start_time);
    }
    s.thread = std::thread([&s] {s.run();});
  } else if (chunk.header.sequence > s.last_sequence + 1 && s.chunk_frames > 0) {
    // Fill lost chunks with silence, so the times of results stay right
    const int64_t lost = chunk.header.sequence - s.last_sequence - 1;
    const auto max_gap = static_cast<int64_t>(s.options.max_gap_seconds * s.last_samplerate);
    const int64_t gap = std::min<int64_t>(lost * static_cast<int64_t>(s.chunk_frames), max_gap);
    Item silence{s.last_samplerate, s.last_channels,
      std::vector<float>(static_cast<std::size_t>(gap) * s.last_channels, 0.0f)};
    s.push(std::move(silence));
    result = std::to_string(lost) + " chunks of <" + s.params.description +
      "> were lost; transcribing silence in their place";
  }
  s.last_sequence = chunk.header.sequence;
  s.chunk_frames = audio.frames();
  s.last_samplerate = audio.samplerate;
  s.last_channels = audio.channels;

  RCLCPP_DEBUG(logging::frames(), "SttStream <%s> queued chunk %u: %zu frames at %d Hz",
    s.params.description.c_str(), chunk.header.sequence, audio.frames(), audio.samplerate);
  if (!s.push(Item{audio.samplerate, audio.channels, std::move(audio.samples)})) {
    if (!s.dropping) {
      s.dropping = true;
      return "the speech-to-text engine is not keeping up with <" + s.params.description +
             ">: audio beyond " + std::to_string(s.options.max_queued_seconds) +
             " s waiting is dropped";
    }
  } else {
    s.dropping = false;
  }
  return result;
}

void SttStream::finish()
{
  {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->finishing = true;
    if (!impl_->started) {
      // No audio ever came: there is no session to finish
      impl_->done = true;
    }
  }
  impl_->changed.notify_all();
}

bool SttStream::wait_done(std::chrono::milliseconds timeout)
{
  std::unique_lock<std::mutex> lock(impl_->mutex);
  return impl_->changed.wait_for(lock, timeout, [this] {return impl_->done.load();});
}

bool SttStream::done() const
{
  return impl_->done;
}

std::optional<std::string> SttStream::error() const
{
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->error;
}

void SttStream::stop()
{
  {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->stop = true;
  }
  impl_->changed.notify_all();
  impl_->slot->wake();
}

SttStream::Clock::time_point SttStream::last_chunk() const
{
  return impl_->last_chunk;
}

const std::string & SttStream::provider() const
{
  return impl_->slot->name();
}

const std::string & SttStream::description() const
{
  return impl_->params.description;
}

}  // namespace audio2_stream
