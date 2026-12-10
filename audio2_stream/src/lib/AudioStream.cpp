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

#include <algorithm>
#include <cmath>
#include <cstring>
#include <ios>
#include <iterator>
#include <fstream>
#include <cstdio>

#include <sndfile.hh>
#include "format.hpp"
#include <audio2_stream/IAudioDeviceProxy.hpp>
#include <audio2_stream/AudioStream.hpp>

namespace
{

namespace alog = audio2_stream::logging;

// For throttling warnings that could otherwise repeat for every chunk
rclcpp::Clock & throttle_clock()
{
  static rclcpp::Clock clock(RCL_STEADY_TIME);
  return clock;
}

constexpr int WARN_THROTTLE_MS = 1000;
// Captured samples at least this loud count as clipped
constexpr float CLIP_LEVEL = 0.999f;
// Warn when more than this fraction of a second's samples are clipped
constexpr double CLIP_WARN_FRACTION = 0.001;
constexpr int CLIP_WARN_THROTTLE_MS = 5000;
// At most one warning this often about jumps in captured audio's timing, which can come in
// bursts (such as while a device hands over audio buffered before capture started)
constexpr int JUMP_WARN_THROTTLE_MS = 5000;

// The format to convert float audio to and from for a device using format, or SFG_INVALID if
// there is no conversion for it
SfgRwFormat sfg_format_from_device(SampleFormat format)
{
  switch (format) {
    case SampleFormat::Float:
      return SFG_FLOAT;
    case SampleFormat::Float64:
      return SFG_DOUBLE;
    case SampleFormat::S16:
      return SFG_SHORT;
    case SampleFormat::S32:
      return SFG_INT;
    default:
      return SFG_INVALID;
  }
}

}  // namespace

std::set<int> AudioStream::combine_samplerates()
{
  if (source_ && !sink_) {
    return source_->config_ranges_->samplerate_values;
  }
  if (sink_ && !source_) {
    return sink_->config_ranges_->samplerate_values;
  }
  if (!source_ && !sink_) {
    RCLCPP_DEBUG(alog::stream(), "<%s> has no source or sink, so no samplerates",
      description_.c_str());
    return {};
  }
  std::set<int> intersection;
  std::set_intersection(
    sink_->config_ranges_->samplerate_values.begin(),
    sink_->config_ranges_->samplerate_values.end(),
    source_->config_ranges_->samplerate_values.begin(),
    source_->config_ranges_->samplerate_values.end(),
    std::inserter(intersection, intersection.begin())
  );
  return intersection;
}

std::set<int> AudioStream::combine_channels()
{
  if (!sink_ && source_) {
    return source_->config_ranges_->channel_values;
  }
  if (!source_ && sink_) {
    return sink_->config_ranges_->channel_values;
  }
  if (!sink_ && !source_) {
    RCLCPP_DEBUG(alog::stream(), "<%s> has no source or sink, so no channel counts",
      description_.c_str());
    return {};
  }
  std::set<int> intersection;
  std::set_intersection(
    sink_->config_ranges_->channel_values.begin(), sink_->config_ranges_->channel_values.end(),
    source_->config_ranges_->channel_values.begin(), source_->config_ranges_->channel_values.end(),
    std::inserter(intersection, intersection.begin())
  );
  return intersection;
}

std::optional<std::string> AudioStream::merge_parms()
{
  auto samplerates = combine_samplerates();
  auto channels = combine_channels();
  if (samplerates.empty()) {
    return std::string("No compatible samplerate found between source and sink");
  }
  if (channels.empty()) {
    return std::string("No compatible channel count found between source and sink");
  }
  return std::nullopt;
}

bool AudioStream::parms_fixed()
{
  return samplerate_ > 0 && channels_ > 0;
}

std::optional<std::string> AudioStream::fix_parms()
{
  if (source_ && !source_->are_parms_bound_) {
    return std::string("Source parameters not bound");
  }
  if (sink_ && !sink_->are_parms_bound_) {
    return std::string("Sink parameters not bound");
  }
  auto samplerates = combine_samplerates();
  auto channels = combine_channels();
  if (samplerates.empty()) {
    return std::string("No compatible samplerate found between source and sink");
  }
  if (channels.empty()) {
    return std::string("No compatible channel count found between source and sink");
  }

      // Prefer the lower value if more than one.
  channels_ = *channels.begin();

  if (samplerates.size() == 1) {
    samplerate_ = *samplerates.begin();
  } else {
    if (samplerates.contains(PREFERRED_RATE)) {
      samplerate_ = PREFERRED_RATE;
    } else {
          // If multiple compatible rates, just pick the middle one.
      samplerate_ = *std::next(samplerates.begin(), samplerates.size() / 2);
    }
  }
  RCLCPP_DEBUG(alog::stream(), "<%s> uses samplerate %d, channels %d", description_.c_str(),
    samplerate_, channels_);
  return std::nullopt;
}

std::optional<std::string> DeviceTerminal::open(
  AudioDirection direction,
  AudioStream * audio_stream)
{
    // Create the platform's default proxy implementation if none provided
  if (!proxy_) {
    proxy_ = make_default_device_proxy();
  }

  if (!audio_stream->parms_fixed()) {
    auto fix_result = audio_stream->fix_parms();
    if (fix_result.has_value()) {
      RCLCPP_ERROR(alog::stream(), "Error fixing audio parameters for DeviceTerminal: %s",
        fix_result->c_str());
      return fix_result;
    }
  }

  DeviceParams params;
  params.device = device_name_;
  params.channels = audio_stream->channels_;
  params.samplerate = audio_stream->samplerate_;
  params.format = sample_format_;

  RCLCPP_INFO(alog::stream(),
    "Opening audio device %s for %s of <%s>: channels=%u, samplerate=%u, format=%d",
    params.device.c_str(), direction == AudioDirection::Playback ? "playback" : "capture",
    audio_stream->description_.c_str(), params.channels, params.samplerate,
    static_cast<int>(params.format));

  auto result = proxy_->open(params, direction);
  if (result.has_value()) {
    return result;
  }
    // proxy_->open may change the format if original is not supported.
  sample_format_ = proxy_->get_format();
  device_rw_format_ = sfg_format_from_device(sample_format_);
  if (device_rw_format_ == SFG_INVALID) {
    proxy_->close();
    return audio2_stream::format("The audio device opened with sample format {}, which audio2 "
             "cannot convert to or from", static_cast<int>(sample_format_));
  }
  if (sample_format_ != SampleFormat::Float) {
    RCLCPP_INFO(alog::stream(), "Audio device %s does not take float audio; converting <%s> "
      "to and from its sample format %d", params.device.c_str(),
      audio_stream->description_.c_str(), static_cast<int>(sample_format_));
  }
  if (audio_stream->samplerate_ != static_cast<int>(params.samplerate)) {
    char buffer[256];
    snprintf(buffer, sizeof(buffer), "Error: Requested samplerate %u, got %u from audio device.",
      audio_stream->samplerate_, params.samplerate);
    return std::string(buffer);
  }
  are_parms_fixed_ = true;
  return std::nullopt;
}

void DeviceTerminal::close()
{
  RCLCPP_DEBUG(alog::stream(), "Closing audio device %s", device_name_.c_str());
  if (proxy_) {
    proxy_->close();
  }
  return;
}

void DeviceSink::run(AudioStream * audio_stream)
{
  assert(audio_stream);
  assert(proxy_);
  RCLCPP_DEBUG(alog::stream(), "DeviceSink of <%s> started", audio_stream->description_.c_str());
  if (audio_stream->shutdown_flag_.load()) {
    RCLCPP_DEBUG(alog::stream(), "DeviceSink of <%s> stopped before it began",
      audio_stream->description_.c_str());
    return;
  }
  bool done = false;
  while (!done && !audio_stream->shutdown_flag_.load()) {
    std::string error_str = proxy_->get_error();
    if (error_str.length() > 0) {
      RCLCPP_ERROR(alog::stream(), "Audio device error playing <%s>: %s",
        audio_stream->description_.c_str(), error_str.c_str());
      break;
    }
    std::vector<uint8_t> audio_data;

        // Wait to pop from queue
    audio_stream->data_available_.wait(false);     // Wait until there's something to process
    RCLCPP_DEBUG(alog::frames(), "DeviceSink woke with %zu chunks queued",
      audio_stream->queue_.read_available());
    audio_stream->data_available_.store(false);

    if (!are_parms_fixed_) {
      if (!audio_stream->parms_fixed()) {
        auto fix_result = audio_stream->fix_parms();
        if (fix_result.has_value()) {
          RCLCPP_ERROR(alog::stream(), "Error fixing audio parameters for DeviceSink: %s",
            fix_result->c_str());
          break;
        }
      }
      if (!audio_stream->parms_fixed()) {
        RCLCPP_ERROR(alog::stream(), "Audio parameters still not fixed");
        break;
      }
          // ToDo: vary format depending on sfg format
      sample_format_ = DEFAULT_SAMPLE_FORMAT;

      auto open_result = open(AudioDirection::Playback, audio_stream);
      if (open_result.has_value()) {
        RCLCPP_ERROR(alog::stream(), "Failed to open audio device in DeviceSink: %s",
          open_result->c_str());
        // Leave through the common exit, which completes the stream's shutdown. Returning
        // here would leave the stream counted as running forever.
        break;
      }
    }

        // empty the queue
    do {
      if (audio_stream->shutdown_flag_.load()) {
          // Stopped (e.g. cancelled): discard the rest of the queued audio
        break;
      }
      auto pop_result = audio_stream->queue_.pop(audio_data);
      if (!pop_result) {
        if (audio_stream->end_of_stream_.load()) {
            // Nothing is pushed after end_of_stream_ is set, but audio may have been pushed
            // between the failed pop and setting it
          if (audio_stream->queue_.read_available() == 0) {
            done = true;
            break;
          }
          continue;
        }
        break;
      }
      if (audio_data.empty()) {
          // This is the signal to close
        done = true;
        break;
      }
      if (audio_stream->muted_.load()) {
        // Muted by another stream: play silence (all-zero bytes in every sample format)
        std::fill(audio_data.begin(), audio_data.end(), 0);
      }
      RCLCPP_DEBUG(alog::frames(), "DeviceSink writing %zu bytes, %zu chunks left in queue",
        audio_data.size(), audio_stream->queue_.read_available());
      // The queue holds float audio (rw_format_)
      const auto * samples = reinterpret_cast<const float *>(audio_data.data());
      int write_result = write_float(samples,
          static_cast<int>(audio_data.size() / sizeof(float)), audio_stream->channels_);
      if (write_result < 0) {
        RCLCPP_ERROR(alog::stream(), "Error writing to audio device: %s",
          proxy_->get_error().c_str());
      } else {
        tap_echo_reference(audio_stream, samples, write_result);
      }
      const std::size_t frame_bytes = audio_stream->channels_ * sizeof(float);
      if (audio_data.size() >= frame_bytes) {
        last_frame_.resize(audio_stream->channels_);
        std::memcpy(last_frame_.data(), audio_data.data() + audio_data.size() - frame_bytes,
          frame_bytes);
      }
    }  while (true);
  }
  if (are_parms_fixed_ && proxy_->get_error().empty()) {
    fade_out(audio_stream, !done);
  }
    // Push silence to fill the buffer before closing
  int silence_frames = DEVICE_BUFFER_SIZE;
  std::vector<float> silence_buffer(
    static_cast<std::size_t>(silence_frames) * std::max(audio_stream->channels_, 0), 0.0f);
  while (silence_frames > 0 && audio_stream->channels_ > 0) {
    int written = write_float(silence_buffer.data(), silence_frames * audio_stream->channels_,
        audio_stream->channels_);
    // The backends return 0 for unrecoverable errors (e.g. a removed device), so stop on
    // that too, or this loops forever and the stream never completes shutdown.
    if (written <= 0) {
      RCLCPP_ERROR(alog::stream(), "Error writing silence to audio device: %s",
        proxy_->get_error().c_str());
      break;
    }
    tap_echo_reference(audio_stream, silence_buffer.data(), written);
    silence_frames -= written / audio_stream->channels_;
  }

  close();
  RCLCPP_DEBUG(alog::stream(), "DeviceSink of <%s> finished", audio_stream->description_.c_str());
  audio_stream->shutdown();
  return;
}

void DeviceSink::fade_out(AudioStream * audio_stream, bool stopped)
{
  if (last_frame_.empty()) {
    return;  // Nothing was written
  }
  const int channels = audio_stream->channels_;
  std::vector<float> fade;
  std::vector<uint8_t> chunk;
  if (stopped && audio_stream->queue_.pop(chunk) && !chunk.empty() &&
    !audio_stream->muted_.load())
  {
    // Continue with the stream's own audio, fading it out
    const std::size_t frames = std::min<std::size_t>(
      chunk.size() / (channels * sizeof(float)),
      std::max(1, audio_stream->samplerate_ * FADE_OUT_MS / 1000));
    fade.resize(frames * channels);
    std::memcpy(fade.data(), chunk.data(), fade.size() * sizeof(float));
    for (std::size_t f = 0; f < frames; ++f) {
      const float gain = 1.0f - static_cast<float>(f + 1) / frames;
      for (int c = 0; c < channels; ++c) {
        fade[f * channels + c] *= gain;
      }
    }
  } else {
    if (std::all_of(last_frame_.begin(), last_frame_.end(), [](float v) {return v == 0.0f;})) {
      return;  // Already silent
    }
    // Ramp the last frame down to zero
    const std::size_t frames = std::max(1, audio_stream->samplerate_ * FADE_OUT_MS / 1000);
    fade.resize(frames * channels);
    for (std::size_t f = 0; f < frames; ++f) {
      const float gain = 1.0f - static_cast<float>(f + 1) / frames;
      for (int c = 0; c < channels; ++c) {
        fade[f * channels + c] = last_frame_[c] * gain;
      }
    }
  }
  RCLCPP_DEBUG(alog::stream(), "DeviceSink fading out over %zu frames", fade.size() / channels);
  const int written = write_float(fade.data(), static_cast<int>(fade.size()), channels);
  if (written < 0) {
    RCLCPP_ERROR(alog::stream(), "Error writing fade out to audio device: %s",
      proxy_->get_error().c_str());
  } else {
    tap_echo_reference(audio_stream, fade.data(), written);
  }
  std::fill(last_frame_.begin(), last_frame_.end(), 0.0f);
}

void DeviceSink::set_echo_reference(std::shared_ptr<audio2_stream::EchoReference> reference)
{
  echo_tap_ = reference ?
    std::make_unique<audio2_stream::EchoReferenceTap>(std::move(reference)) : nullptr;
}

int DeviceSink::write_float(const float * data, int samples, int channels)
{
  if (device_rw_format_ == SFG_FLOAT) {
    return proxy_->write(samples, const_cast<float *>(data), channels,
      nullptr);  // No shutdown flag, so that what is written is played out
  }
  device_buffer_.resize(static_cast<std::size_t>(std::max(samples, 0)) *
    sample_size_from_sfg_format(device_rw_format_));
  if (convert_types(SFG_FLOAT, device_rw_format_, data, device_buffer_.data(), samples) !=
    samples)
  {
    RCLCPP_ERROR(alog::stream(), "Cannot convert audio to the device's sample format %d",
      static_cast<int>(sample_format_));
    return -1;
  }
  return proxy_->write(samples, device_buffer_.data(), channels, nullptr);
}

void DeviceSink::tap_echo_reference(AudioStream * audio_stream, const float * data, int samples)
{
  const int channels = audio_stream->channels_;
  const int samplerate = audio_stream->samplerate_;
  if (!echo_tap_ || samples <= 0 || channels <= 0 || samplerate <= 0) {
    return;
  }
  const std::size_t frames = static_cast<std::size_t>(samples / channels);
  // The device's delay includes the frames just written; the first of them is heard once the
  // rest of the delay has played. If the backend cannot tell, stamp the audio now: early, which
  // the echo canceller's filter tail absorbs, rather than late, which it cannot.
  auto play_time = std::chrono::steady_clock::now();
  const long delay = proxy_->delay_frames();
  if (delay > static_cast<long>(frames)) {
    const double seconds = static_cast<double>(delay - static_cast<long>(frames)) / samplerate;
    play_time += std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(seconds));
  }
  echo_tap_->add(data, frames, channels, samplerate, play_time);
}

void DeviceSource::run(AudioStream * audio_stream)
{
  assert(audio_stream);
  RCLCPP_DEBUG(alog::stream(), "DeviceSource of <%s> started",
    audio_stream->description_.c_str());
  std::vector<uint8_t> audio_data;
    // Add capacity to audio_data to hold one queue chunk of audio.
  auto bytes_per_chunk = audio_stream->queue_frames_ * audio_stream->channels_ *
    sample_size_from_sfg_format(SFG_RW_FORMAT);

  while (!audio_stream->shutdown_flag_.load()) {
    audio_data.resize(bytes_per_chunk);
    if (!proxy_ || !proxy_->is_open()) {
      RCLCPP_ERROR(alog::stream(), "Cannot capture <%s>: the audio device is not open",
        audio_stream->description_.c_str());
      break;
    }
    if (audio_stream->queue_.write_available() == 0) {
            // Queue is full, wait briefly
            // TODO(rkent): How to handle this?
      RCLCPP_DEBUG(alog::frames(), "DeviceSource waiting for space in the audio queue");
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      continue;
    }
    // Read float audio straight into the chunk; other formats are converted to float
    const int chunk_samples = audio_stream->queue_frames_ * audio_stream->channels_;
    void * read_buffer = audio_data.data();
    if (device_rw_format_ != SFG_FLOAT) {
      device_buffer_.resize(static_cast<std::size_t>(chunk_samples) *
        sample_size_from_sfg_format(device_rw_format_));
      read_buffer = device_buffer_.data();
    }
    auto read_result = proxy_->read(chunk_samples, read_buffer, audio_stream->channels_,
        &audio_stream->shutdown_flag_);
    if (read_result < 0) {
      RCLCPP_ERROR(alog::stream(), "Error reading from audio device of <%s>: %s",
        audio_stream->description_.c_str(), proxy_->get_error().c_str());
      break;
    }
    if (device_rw_format_ != SFG_FLOAT &&
      convert_types(device_rw_format_, SFG_FLOAT, device_buffer_.data(), audio_data.data(),
      read_result) != read_result)
    {
      RCLCPP_ERROR(alog::stream(), "Cannot convert audio from the device's sample format %d",
        static_cast<int>(sample_format_));
      break;
    }
    audio_data.resize(read_result * sample_size_from_sfg_format(SFG_RW_FORMAT));
    if (raw_output_.stream && read_result > 0) {
      push_copy(raw_output_, audio_stream, reinterpret_cast<const float *>(audio_data.data()),
        static_cast<std::size_t>(read_result / audio_stream->channels_), audio_stream->channels_);
    }
    if (echo_canceller_ && read_result > 0) {
      cancel_echo(audio_stream, reinterpret_cast<float *>(audio_data.data()),
        static_cast<std::size_t>(read_result / audio_stream->channels_));
    }
    if (!audio_stream->queue_.push(audio_data)) {
            // We should not reach here since we checked write_available above
      RCLCPP_WARN_THROTTLE(alog::stream(), throttle_clock(), WARN_THROTTLE_MS,
        "Audio queue is full, dropping captured audio for <%s>",
        audio_stream->description_.c_str());
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    } else {
      RCLCPP_DEBUG(alog::frames(), "DeviceSource queued %d samples, %zu chunks in queue",
        read_result, audio_stream->queue_.read_available());
    }
    audio_stream->data_available_.store(true);
    audio_stream->data_available_.notify_one();
  }

  // End the stream, whether capture was stopped or failed, so its sink finishes (a MessageSink
  // publishes the end of stream) rather than waiting forever for audio
  audio_stream->push_empty_to_queue();
  for (auto * output : {&raw_output_, &reference_output_}) {
    if (output->stream) {
      output->stream->push_empty_to_queue();
    }
  }
  close();
  RCLCPP_DEBUG(alog::stream(), "DeviceSource of <%s> finished",
    audio_stream->description_.c_str());
  return;
}

std::optional<std::string> DeviceSource::set_echo_canceller(
  std::shared_ptr<audio2_stream::EchoReference> reference,
  const audio2_stream::EchoCanceller::Options & options,
  double delay_ms)
{
  if (!reference) {
    echo_reference_.reset();
    echo_canceller_.reset();
    return std::nullopt;
  }
  if (reference->samplerate() != options.samplerate) {
    return "Echo reference samplerate " + std::to_string(reference->samplerate()) +
           " differs from capture samplerate " + std::to_string(options.samplerate);
  }
  try {
    echo_canceller_ = std::make_unique<audio2_stream::EchoCanceller>(options);
  } catch (const std::exception & e) {
    return std::string(e.what());
  }
  echo_reference_ = std::move(reference);
  echo_delay_ms_ = delay_ms;
  echo_cursor_.reset();
  return std::nullopt;
}

void DeviceSource::cancel_echo(AudioStream * audio_stream, float * data, std::size_t frames)
{
  const auto & options = echo_canceller_->options();
  if (audio_stream->samplerate_ != options.samplerate ||
    audio_stream->channels_ != options.channels)
  {
    RCLCPP_ERROR(alog::stream(),
      "Echo cancellation for <%s> expects audio at %d Hz with %d channels, but the device "
      "gives %d Hz with %d channels; capturing without it",
      audio_stream->description_.c_str(), options.samplerate, options.channels,
      audio_stream->samplerate_, audio_stream->channels_);
    echo_canceller_.reset();
    echo_reference_.reset();
    return;
  }
  // The frames just read were recorded before those still waiting in the device
  const long delay = std::max(0L, proxy_->delay_frames());
  const double seconds_ago = static_cast<double>(delay + static_cast<long>(frames)) /
    options.samplerate + echo_delay_ms_ / 1000.0;
  const auto capture_time = std::chrono::steady_clock::now() -
    std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(seconds_ago));
  bool reanchored = false;
  const int64_t start = echo_cursor_.place(echo_reference_->index_at(capture_time), frames,
      options.samplerate, reanchored);
  if (reanchored && echo_cursor_.last_jump() != 0) {
    RCLCPP_WARN_THROTTLE(alog::stream(), throttle_clock(), JUMP_WARN_THROTTLE_MS,
      "Captured audio's timing for <%s> jumped by %.1f ms (an overrun?); echo cancellation will "
      "re-adapt", audio_stream->description_.c_str(),
      1000.0 * static_cast<double>(echo_cursor_.last_jump()) / options.samplerate);
  }
  echo_reference_buffer_.resize(frames);
  echo_reference_->read(start, echo_reference_buffer_.data(), frames);
  check_clipping(audio_stream, data, frames * options.channels);
  if (reference_output_.stream) {
    push_copy(reference_output_, audio_stream, echo_reference_buffer_.data(), frames, 1);
  }
  echo_canceller_->process(data, echo_reference_buffer_.data(), frames);
}

void DeviceSource::push_copy(
  CopyOutput & output, AudioStream * audio_stream, const float * data,
  std::size_t frames, int channels)
{
  const std::size_t samples = frames * static_cast<std::size_t>(channels);
  std::vector<uint8_t> chunk(samples * sizeof(float));
  if (echo_canceller_) {
    // The canceller returns audio one processing frame late; delay the copy as much
    if (!output.primed) {
      output.delay.assign(echo_canceller_->frame_size() * channels, 0.0f);
      output.primed = true;
    }
    output.delay.insert(output.delay.end(), data, data + samples);
    std::memcpy(chunk.data(), output.delay.data(), chunk.size());
    output.delay.erase(output.delay.begin(), output.delay.begin() + samples);
  } else {
    std::memcpy(chunk.data(), data, chunk.size());
  }
  if (!output.stream->queue_.push(chunk)) {
    RCLCPP_WARN_THROTTLE(alog::stream(), throttle_clock(), WARN_THROTTLE_MS,
      "Audio queue is full, dropping a copy of the captured audio of <%s> for <%s>",
      audio_stream->description_.c_str(), output.stream->description_.c_str());
  }
  output.stream->data_available_.store(true);
  output.stream->data_available_.notify_one();
}

void DeviceSource::check_clipping(
  AudioStream * audio_stream, const float * data,
  std::size_t samples)
{
  for (std::size_t i = 0; i < samples; ++i) {
    if (std::fabs(data[i]) >= CLIP_LEVEL) {
      ++clip_count_;
    }
  }
  clip_samples_ += samples;
  // Judge each second of audio
  const std::size_t window = static_cast<std::size_t>(audio_stream->samplerate_) *
    audio_stream->channels_;
  if (clip_samples_ < window) {
    return;
  }
  const double fraction = static_cast<double>(clip_count_) / clip_samples_;
  if (fraction > CLIP_WARN_FRACTION) {
    RCLCPP_WARN_THROTTLE(alog::stream(), throttle_clock(), CLIP_WARN_THROTTLE_MS,
      "The microphone of <%s> is clipping (%.1f%% of samples at full scale), so echo "
      "cancellation cannot remove the echo: lower the capture gain or the speaker volume",
      audio_stream->description_.c_str(), 100.0 * fraction);
  }
  clip_samples_ = 0;
  clip_count_ = 0;
}

std::optional<std::string> SndFileSource::open()
{
  sndfileh_ = SndfileHandle(file_path_.c_str());
  if (sndfileh_.error()) {
    return sndfileh_.strError();
  }

  int sf_channels = sndfileh_.channels();
  int sf_samplerate = sndfileh_.samplerate();
  int sndfile_format = sndfileh_.format();
  config_ranges_->samplerate_values = {sf_samplerate};
  config_ranges_->channel_values = {sf_channels};
  are_parms_bound_ = true;
      // TODO(rkent): no need to limit the format here.
  RCLCPP_DEBUG(alog::stream(), "Opened file %s: channels=%d, samplerate=%d, format=0x%X",
    file_path_.c_str(), sf_channels, sf_samplerate, sndfile_format);

  return std::nullopt;
}

void SndFileSource::run(AudioStream * audio_stream)
{
  assert(audio_stream);
  do {
    auto open_result = open();
    if (open_result.has_value()) {
      RCLCPP_ERROR(alog::stream(), "Cannot open file <%s>: %s", file_path_.c_str(),
          open_result.value().c_str());
      break;
    }
    auto fix_result = audio_stream->fix_parms();
    if (fix_result.has_value()) {
      RCLCPP_ERROR(alog::stream(), "Error fixing audio parameters for file <%s>: %s",
        file_path_.c_str(),
          fix_result.value().c_str());
      break;
    }
    audio_stream->process_fileh(sndfileh_, loop_);
  } while (false);

      // push to queue one last time to signal end of stream
  audio_stream->push_empty_to_queue();
}

rclcpp::Time MessageSink::now() const
{
  return clock_ ? clock_->now() : rclcpp::Clock().now();
}

void MessageSink::run(AudioStream * audio_stream)
{
  assert(audio_stream);
  RCLCPP_DEBUG(alog::stream(), "Sending <%s> to topic %s", description_.c_str(),
    topic_.c_str());
  uint32_t sequence_number = 0;
  auto uuid = generate_uuid();

  std::vector<uint8_t> audio_data;    // to hold popped audio data

    // snd_file_write is used to hold the serialized audio chunk including header
    // TODO(rkent): determine appropriate buffer size
  std::vector<unsigned char> snd_file_write;
  auto bytes_per_chunk = audio_stream->queue_frames_ * audio_stream->channels_ *
    sample_size_from_sfg_format(SFG_RW_FORMAT);
  size_t file_size = bytes_per_chunk + MAX_HEADER;
  snd_file_write.reserve(file_size);

    // Messages will be sent at a constant rate based on samplerate and buffer size.
  auto duration = std::chrono::microseconds(static_cast<int64_t>(1'000'000.0 *
      audio_stream->queue_frames_ / (audio_stream->samplerate_)));
  auto next_time = std::chrono::steady_clock::now();

    // Wait to pop from queue. After the first, we rely on time only.
  audio_stream->data_available_.wait(false);   // Wait until there's something to process
  audio_stream->data_available_.store(false);

  bool done = false;
  while (!done) {
        // Send a single chunk as a message
    if (audio_stream->queue_.pop(audio_data)) {
      if (audio_data.empty()) {
            // The source signals end of stream with an empty buffer
        break;
      }

            // Create and populate the AudioChunk message
      auto message = std::make_unique<audio2_stream_msgs::msg::AudioChunk>();
      message->header.handle = handle_;
      message->header.description = description_;
      message->header.volume = 1.0f;       // Placeholder volume
      message->header.sequence = ++sequence_number;
      message->header.chunk_start_time = now();
      message->header.uuid = uuid;

            // Create a virtual sound file in memory for topic publish
      auto data_size = audio_data.size();

      // An encoding failure ends the stream: the end of stream is still published below, so
      // that subscribers do not wait for more
      VIO_SOUNDFILE_HANDLE m_vio_sndfileh;
      if (auto err = wopen_vio_to_vector(snd_file_write, m_vio_sndfileh, SFG_RW_FORMAT, sfFormat_,
        audio_stream->channels_, audio_stream->samplerate_, audio_stream->queue_frames_))
      {
        RCLCPP_ERROR(alog::stream(), "Failed to open sound file for writing to buffer: %s",
          err->c_str());
        break;
      }

      auto data_samples = static_cast<int>(data_size) / sample_size_from_sfg_format(SFG_RW_FORMAT);
      int samples_written = sfg_write_convert(m_vio_sndfileh.fileh, SFG_RW_FORMAT, SFG_RW_FORMAT,
                reinterpret_cast<char *>(audio_data.data()), data_samples);
      if (samples_written != data_samples) {
        RCLCPP_ERROR(alog::stream(),
          "Error writing audio data to virtual sound file: expected %d samples, wrote %d samples",
          data_samples, samples_written);
        break;
      }

            // Copy the serialized data into message.data
      message->data.reserve(samples_written * sample_size_from_sfg_format(SFG_RW_FORMAT) +
        MAX_HEADER);
      std::copy(snd_file_write.data(), snd_file_write.data() + m_vio_sndfileh.vio_data.length,
                      std::back_inserter(message->data));

            // Publish the message
      publisher_->publish(std::move(message));

      RCLCPP_DEBUG(alog::frames(), "MessageSink sent chunk %u of %zu bytes", sequence_number,
        audio_data.size());
    } else {
            // No data available. Maybe shutdown was requested.
      if (audio_stream->shutdown_flag_.load()) {
        done = true;
      } else {
        RCLCPP_DEBUG(alog::frames(), "MessageSink has no audio queued, continuing");
      }
    }
    next_time += duration;
    std::this_thread::sleep_until(next_time);
  }

    // Send a last message indicating end of stream.
  auto message = std::make_unique<audio2_stream_msgs::msg::AudioChunk>();
  message->header.handle = handle_;
  message->header.description = description_;
  message->header.volume = 1.0f;   // Placeholder volume
  message->header.sequence = message->header.SEQUENCE_EOS;
  message->header.chunk_start_time = now();
  message->header.uuid = uuid;

  publisher_->publish(std::move(message));

  RCLCPP_DEBUG(alog::stream(), "Finished sending <%s> to topic %s", description_.c_str(),
    topic_.c_str());
}

void MessageSource::run([[maybe_unused]] AudioStream * audio_stream)
{
    // This is just a placeholder, no need for a separate thread as ros2 handles callbacks.
}

void MessageSource::callback(
  const audio2_stream_msgs::msg::AudioChunk::SharedPtr message,
  AudioStream * audio_stream
)
{
  assert(audio_stream);
  RCLCPP_DEBUG(alog::frames(), "MessageSource received chunk %u of %zu bytes",
    message->header.sequence, message->data.size());
  if (message->header.sequence == message->header.SEQUENCE_EOS) {
    RCLCPP_DEBUG(alog::stream(), "Received end of stream for <%s>",
      audio_stream->description_.c_str());
        // Let the sink play out the queued audio and then shut the stream down on its own
        // thread. Calling shutdown() here would block the executor until playback ends.
    audio_stream->push_empty_to_queue();
    return;
  }

  VIO_SOUNDFILE_HANDLE vio_handle;

  if (auto err = ropen_vio_from_vector(message->data, vio_handle)) {
    RCLCPP_ERROR(alog::stream(), "Failed to open sound file for reading from buffer: %s",
      err->c_str());
    return;
  }

  auto r_format = sfg_format_from_sndfile_format(vio_handle.fileh.format());
  auto w_format = audio_stream->sink_->rw_format_;
  std::vector<uint8_t> r_buffer;
  std::vector<uint8_t> w_buffer;
  auto result = create_convert_vectors(r_format, w_format,
    audio_stream->queue_frames_ * vio_handle.fileh.channels(), r_buffer, w_buffer);
  if (result.has_value()) {
    RCLCPP_ERROR(alog::stream(), "Failed to create convert vectors: %s", result.value().c_str());
    return;
  }
  while (!audio_stream->shutdown_flag_.load()) {
    int samples_read = sfg_read(vio_handle.fileh, r_format, r_buffer.data(),
      audio_stream->queue_frames_ * vio_handle.fileh.channels());
    if (samples_read <= 0) {
      break;       // End of file or error
    }
    int samples_converted = convert_types(r_format, w_format, r_buffer.data(), w_buffer.data(),
      samples_read);
    if (samples_converted < 0) {
      RCLCPP_ERROR(alog::stream(), "Error converting audio data for streaming: %d",
        samples_converted);
      break;
    } else if (samples_converted != samples_read) {
      RCLCPP_ERROR(alog::stream(), "Mismatch in converted samples count: expected %d, got %d",
        samples_read, samples_converted);
      break;
    }

        // Resize buffer to actual converted sample count to avoid pushing garbage data
    w_buffer.resize(samples_converted * sample_size_from_sfg_format(w_format));

        // Try to push to the queue without blocking.
        // If the queue is full, drop this chunk to avoid blocking the ROS2 executor.
        // Blocking here would prevent other callbacks from running and cause message delivery
        // delays.
    if (!audio_stream->queue_.push(w_buffer)) {
      RCLCPP_WARN_THROTTLE(alog::stream(), throttle_clock(), WARN_THROTTLE_MS,
        "Audio queue is full, dropping audio chunk of <%s>", audio_stream->description_.c_str());
            // TODO(rkent): move this to another thread to avoid blocking the callback?
            // Still notify in case the consumer is waiting
      audio_stream->data_available_.store(true);
      audio_stream->data_available_.notify_one();
      continue;
    }
    RCLCPP_DEBUG(alog::frames(), "MessageSource queued %d samples, %zu chunks in queue",
      samples_converted, audio_stream->queue_.read_available());
    audio_stream->data_available_.store(true);
    audio_stream->data_available_.notify_one();
  }
}

std::optional<std::string> AudioStream::start()
{
  // Do an initial check to make sure source and sink are compatible before starting threads
  auto merge_parms_result = merge_parms();
  if (merge_parms_result.has_value()) {
    return merge_parms_result;
  }
  RCLCPP_DEBUG(alog::stream(), "Starting threads of <%s>", description_.c_str());
  started_ = true;
  source_done_.store(!source_);
  if (sink_) {
    sink_thread_ = std::make_unique<std::jthread>(&AudioStream::run_sink_thread, this);
  }
  if (source_) {
    source_thread_ = std::make_unique<std::jthread>(&AudioStream::run_source_thread, this);
  }
  return std::nullopt;
}

// An exception escaping a thread would terminate the whole process, so the thread functions
// contain it and end the stream the way the terminal would have.
void AudioStream::run_sink_thread()
{
  sink_thread_id_.store(std::this_thread::get_id());
  try {
    sink_->run(this);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(alog::stream(), "Sink of <%s> failed: %s", description_.c_str(), e.what());
    shutdown();
  } catch (...) {
    RCLCPP_ERROR(alog::stream(), "Sink of <%s> failed: unknown exception", description_.c_str());
    shutdown();
  }
  sink_done_.store(true);
}

void AudioStream::run_source_thread()
{
  source_thread_id_.store(std::this_thread::get_id());
  try {
    source_->run(this);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(alog::stream(), "Source of <%s> failed: %s", description_.c_str(), e.what());
    push_empty_to_queue();
  } catch (...) {
    RCLCPP_ERROR(alog::stream(), "Source of <%s> failed: unknown exception", description_.c_str());
    push_empty_to_queue();
  }
  source_done_.store(true);
  source_done_.notify_all();
}

void AudioStream::request_shutdown()
{
  RCLCPP_DEBUG(alog::stream(), "Stop requested for <%s>", description_.c_str());
  shutdown_flag_.store(true);
  data_available_.store(true);
  data_available_.notify_all();
  if (source_) {
    source_->on_shutdown_requested();
  }
  if (!sink_thread_ && !source_thread_) {
    // No thread will complete the shutdown
    shutdown_complete_.store(true);
  }
}

void AudioStream::shutdown()
{
  RCLCPP_DEBUG(alog::stream(), "Shutting down <%s>", description_.c_str());
  shutdown_flag_.store(true);
  data_available_.store(true);
  data_available_.notify_all();
  if (source_) {
    source_->on_shutdown_requested();
  }

  // The stream's own threads never join: a thread cannot join itself, and the sink calls this
  // when it finishes, possibly while another thread is also shutting the stream down. Two
  // threads joining the same thread at once is undefined and can hang. The sink instead waits
  // for the source to finish.
  auto current_thread_id = std::this_thread::get_id();
  if (current_thread_id == source_thread_id_.load()) {
    return;  // The source finishes on its own once shutdown_flag_ is seen
  }
  if (current_thread_id == sink_thread_id_.load()) {
    source_done_.wait(false);
  } else if (!join_claimed_.exchange(true)) {
    // The first other thread to get here joins; any others wait until it has finished
    if (source_thread_ && source_thread_->joinable()) {
      source_thread_->join();
    }
    if (sink_thread_ && sink_thread_->joinable()) {
      sink_thread_->join();
    }
    joined_.store(true);
    joined_.notify_all();
  } else {
    joined_.wait(false);
  }
  RCLCPP_DEBUG(alog::stream(), "Shut down <%s>", description_.c_str());
  shutdown_complete_.store(true);
}

void AudioStream::process_fileh(SndfileHandle & fileh, bool loop)
{
  int samplerate = fileh.samplerate();
    // Messages will be sent at a constant rate based on samplerate and buffer size.
  auto duration = std::chrono::microseconds(static_cast<int64_t>(1'000'000.0 *
      queue_frames_ / (samplerate)));

        // These were probably set during the open, but reset here to be sure.
  if (source_) {
    source_->config_ranges_->samplerate_values = {fileh.samplerate()};
    source_->config_ranges_->channel_values = {fileh.channels()};
    source_->are_parms_bound_ = true;
  }
  if (!parms_fixed()) {
    auto fix_result = fix_parms();
    if (fix_result.has_value()) {
      RCLCPP_ERROR(alog::stream(), "Error fixing audio parameters for file source: %s",
        fix_result->c_str());
      return;
    }
  }
  if (loop) {
    loop_fileh(fileh);
    return;
  }
  auto r_format = sfg_format_from_sndfile_format(fileh.format());
  auto w_format = (sink_) ? sink_->rw_format_ : SFG_FLOAT;
  RCLCPP_DEBUG(alog::stream(), "Reading <%s>: %lld frames, file format 0x%X, r_format %d, "
    "w_format %d", description_.c_str(), static_cast<long long>(fileh.frames()), fileh.format(),
    r_format, w_format);
  std::vector<uint8_t> r_buffer;
  std::vector<uint8_t> w_buffer;
  auto result = create_convert_vectors(r_format, w_format,
    queue_frames_ * fileh.channels(), r_buffer, w_buffer);
  if (result.has_value()) {
    RCLCPP_ERROR(alog::stream(), "Failed to create convert vectors: %s", result.value().c_str());
    return;
  }

  auto next_time = std::chrono::steady_clock::now();
  while (!shutdown_flag_.load()) {
    int samples_read = sfg_read(fileh, r_format, r_buffer.data(),
      queue_frames_ * fileh.channels());
    if (samples_read <= 0) {
      break;       // End of file or error
    }
    int samples_converted = convert_types(r_format, w_format, r_buffer.data(), w_buffer.data(),
      samples_read);
    if (samples_converted < 0) {
      RCLCPP_ERROR(alog::stream(), "Error converting audio data for streaming: %d",
        samples_converted);
      break;
    } else if (samples_converted != samples_read) {
      RCLCPP_ERROR(alog::stream(), "Mismatch in converted samples count: expected %d, got %d",
        samples_read, samples_converted);
      break;
    }

        // Resize buffer to actual converted sample count to avoid pushing garbage data
    w_buffer.resize(samples_converted * sample_size_from_sfg_format(w_format));

        // Try to push to the queue without blocking.
    if (!queue_.push(w_buffer)) {
      RCLCPP_WARN_THROTTLE(alog::stream(), throttle_clock(), WARN_THROTTLE_MS,
        "Audio queue is full, dropping audio chunk of <%s>", description_.c_str());
            // TODO(rkent): move this to another thread to avoid blocking the callback?
            // Still notify in case the consumer is waiting
      data_available_.store(true);
      data_available_.notify_one();
      continue;
    }
    RCLCPP_DEBUG(alog::frames(), "File source queued %d samples, %zu chunks in queue",
      samples_converted, queue_.read_available());
    data_available_.store(true);
    data_available_.notify_one();
    next_time += duration;
    std::this_thread::sleep_until(next_time);
  }
}

void AudioStream::loop_fileh(SndfileHandle & fileh)
{
  const int channels = fileh.channels();
  const sf_count_t length = fileh.frames();
  if (length <= 0) {
    RCLCPP_ERROR(alog::stream(), "Cannot loop <%s>: the file has no audio", description_.c_str());
    return;
  }
  // The seam replaces the file's last fade frames with them faded out, mixed with its first
  // fade frames faded in, so each pass after the first starts at frame fade
  const sf_count_t fade = std::min<sf_count_t>(
    static_cast<sf_count_t>(fileh.samplerate()) * LOOP_CROSSFADE_MS / 1000, length / 2);
  const sf_count_t fade_start = length - fade;
  std::vector<float> head(static_cast<std::size_t>(fade) * channels);
  std::vector<float> seam(head.size());
  std::vector<float> buffer(static_cast<std::size_t>(queue_frames_) * channels);
  if (fileh.readf(head.data(), fade) != fade || fileh.seek(0, SEEK_SET) != 0) {
    RCLCPP_ERROR(alog::stream(), "Cannot loop <%s>: cannot read or seek in the file",
      description_.c_str());
    return;
  }

  std::optional<std::string> error;
  sf_count_t position = 0;  // Next frame to read
  while (!shutdown_flag_.load() && !error) {
    while (position < fade_start && !shutdown_flag_.load() && !error) {
      const sf_count_t frames = fileh.readf(buffer.data(),
        std::min<sf_count_t>(queue_frames_, fade_start - position));
      if (frames <= 0) {
        error = "the file ended before its reported length";
        break;
      }
      error = push_source_audio(buffer.data(), static_cast<std::size_t>(frames), SFG_FLOAT);
      position += frames;
    }
    if (shutdown_flag_.load() || error) {
      break;
    }
    if (fileh.readf(seam.data(), fade) != fade) {
      error = "the file ended before its reported length";
      break;
    }
    // Equal-power gains, since the two ends are usually not alike: a linear crossfade would
    // dip in loudness at its middle
    for (sf_count_t f = 0; f < fade; ++f) {
      const double t = (f + 0.5) / fade * M_PI / 2;
      const float out = static_cast<float>(std::cos(t));
      const float in = static_cast<float>(std::sin(t));
      for (int c = 0; c < channels; ++c) {
        const std::size_t i = static_cast<std::size_t>(f) * channels + c;
        seam[i] = seam[i] * out + head[i] * in;
      }
    }
    error = push_source_audio(seam.data(), static_cast<std::size_t>(fade), SFG_FLOAT);
    // Continue after the start just played in the seam. Seeking there directly is not
    // sample-accurate for some formats (libsndfile 1.2 Ogg Vorbis decodes wrong samples after
    // seeking inside the file), which would be heard as a click, so seek to the start, which
    // is exact, and read past it.
    if (!error && (fileh.seek(0, SEEK_SET) != 0 || fileh.readf(seam.data(), fade) != fade)) {
      error = "cannot seek in the file";
    }
    position = fade;
    RCLCPP_DEBUG(alog::stream(), "Restarting loop of <%s>", description_.c_str());
  }
  if (!error) {
    error = flush_source_audio();  // Discards the partial chunk once shutdown is requested
  }
  if (error) {
    RCLCPP_ERROR(alog::stream(), "Cannot loop <%s>: %s", description_.c_str(), error->c_str());
  }
}

void AudioStream::process_raw(std::vector<uint8_t> & audio_data, SfgRwFormat r_format)
{
  RCLCPP_DEBUG(alog::stream(), "Queueing %zu bytes of raw audio for <%s>", audio_data.size(),
    description_.c_str());
  if (!parms_fixed()) {
    auto fix_result = fix_parms();
    if (fix_result.has_value()) {
      RCLCPP_ERROR(alog::stream(), "Error fixing audio parameters for raw source: %s",
        fix_result->c_str());
      return;
    }
  }
  // A trailing partial frame is dropped
  std::size_t frame_bytes = static_cast<std::size_t>(channels_) *
    sample_size_from_sfg_format(r_format);
  auto result = push_source_audio(audio_data.data(), audio_data.size() / frame_bytes, r_format);
  if (!result) {
    result = flush_source_audio();
  }
  if (result) {
    RCLCPP_ERROR(alog::stream(), "Error queueing raw audio for <%s>: %s", description_.c_str(),
      result->c_str());
  }
}

std::optional<std::string> AudioStream::push_source_audio(
  const void * data, std::size_t frames,
  SfgRwFormat r_format)
{
  if (!parms_fixed()) {
    if (auto fix_result = fix_parms()) {
      return "Cannot fix audio parameters: " + *fix_result;
    }
  }
  if (!source_pending_.empty() && r_format != source_pending_format_) {
    if (auto flush_result = flush_source_audio()) {
      return flush_result;
    }
  }
  source_pending_format_ = r_format;

  const std::size_t sample_bytes = sample_size_from_sfg_format(r_format);
  const std::size_t chunk_samples = static_cast<std::size_t>(queue_frames_) * channels_;
  const std::size_t chunk_bytes = chunk_samples * sample_bytes;
  const auto * input = static_cast<const uint8_t *>(data);
  std::size_t remaining = frames * channels_ * sample_bytes;

  while (remaining > 0 && !shutdown_flag_.load()) {
    if (source_pending_.empty() && remaining >= chunk_bytes) {
      // A whole chunk is available, so convert it in place without copying
      if (auto result = push_source_chunk(input, chunk_samples, r_format)) {
        return result;
      }
      input += chunk_bytes;
      remaining -= chunk_bytes;
      continue;
    }
    std::size_t take = std::min(chunk_bytes - source_pending_.size(), remaining);
    source_pending_.insert(source_pending_.end(), input, input + take);
    input += take;
    remaining -= take;
    if (source_pending_.size() == chunk_bytes) {
      auto result = push_source_chunk(source_pending_.data(), chunk_samples, r_format);
      source_pending_.clear();
      if (result) {
        return result;
      }
    }
  }
  return std::nullopt;
}

std::optional<std::string> AudioStream::flush_source_audio()
{
  if (source_pending_.empty()) {
    return std::nullopt;
  }
  std::vector<uint8_t> pending;
  pending.swap(source_pending_);
  if (shutdown_flag_.load()) {
    return std::nullopt;
  }
  int samples = pending.size() / sample_size_from_sfg_format(source_pending_format_);
  return push_source_chunk(pending.data(), samples, source_pending_format_);
}

std::optional<std::string> AudioStream::set_source_format(int samplerate, int channels)
{
  if (parms_fixed()) {
    if (samplerate != samplerate_ || channels != channels_) {
      return audio2_stream::format(
        "source format {} Hz, {} channels differs from the stream's {} Hz, "
               "{} channels", samplerate, channels, samplerate_, channels_);
    }
    return std::nullopt;
  }
  if (source_) {
    source_->config_ranges_->samplerate_values = {samplerate};
    source_->config_ranges_->channel_values = {channels};
    source_->are_parms_bound_ = true;
  }
  if (auto fix_result = fix_parms()) {
    return audio2_stream::format("cannot play {} Hz, {} channels: {}", samplerate, channels,
      *fix_result);
  }
  return std::nullopt;
}

std::optional<std::string> AudioStream::push_source_chunk(
  const uint8_t * data, int samples,
  SfgRwFormat r_format)
{
  auto w_format = (sink_) ? sink_->rw_format_ : SFG_FLOAT;
  std::vector<uint8_t> w_buffer(static_cast<std::size_t>(samples) *
    sample_size_from_sfg_format(w_format));
  int samples_converted = convert_types(r_format, w_format, data, w_buffer.data(), samples);
  if (samples_converted < 0) {
    return audio2_stream::format("Error converting audio data for streaming: {}",
      samples_converted);
  } else if (samples_converted != samples) {
    return audio2_stream::format("Mismatch in converted samples count: expected {}, got {}",
      samples,
      samples_converted);
  }

  // Pace from now if the source fell well behind (for example while it was generating audio),
  // rather than catching up with a burst that could overflow the queue. Smaller lateness, such
  // as the thread waking a little after the chunk was due, is caught up: restarting the schedule
  // for it would lose that time on every chunk, running the source slower than real time, so
  // that the device's buffer drains and it plays gaps.
  auto now = std::chrono::steady_clock::now();
  if (!source_next_time_ ||
    *source_next_time_ + std::chrono::milliseconds(SOURCE_RESCHEDULE_MS) < now)
  {
    source_next_time_ = now;
  }

  // Try to push to the queue without blocking
  if (queue_.push(w_buffer)) {
    RCLCPP_DEBUG(alog::frames(), "Source queued %d samples, %zu chunks in queue",
      samples_converted, queue_.read_available());
  } else {
    RCLCPP_WARN_THROTTLE(alog::stream(), throttle_clock(), WARN_THROTTLE_MS,
      "Audio queue is full, dropping audio chunk of <%s>", description_.c_str());
  }
  // Notify even when the chunk was dropped, in case the consumer is waiting
  data_available_.store(true);
  data_available_.notify_one();

  int frames = samples / channels_;
  *source_next_time_ += std::chrono::microseconds(
    static_cast<int64_t>(1'000'000.0 * frames / samplerate_));
  std::this_thread::sleep_until(*source_next_time_);
  return std::nullopt;
}

void AudioStream::push_empty_to_queue()
{
  std::vector<uint8_t> empty_buffer;
  if (!queue_.push(empty_buffer)) {
    end_of_stream_.store(true);
  }
  data_available_.store(true);
  data_available_.notify_one();
}

namespace
{

SfgRwFormat sfg_format_from_tts(audio2_stream::TtsSampleFormat format)
{
  switch (format) {
    case audio2_stream::TtsSampleFormat::S16:
      return SFG_SHORT;
    case audio2_stream::TtsSampleFormat::S32:
      return SFG_INT;
    case audio2_stream::TtsSampleFormat::F32:
      return SFG_FLOAT;
  }
  return SFG_INVALID;
}

}  // namespace

void TtsSource::run(AudioStream * audio_stream)
{
  assert(audio_stream);
  const std::string & name = slot_->name();
  RCLCPP_DEBUG(alog::stream(), "Text-to-speech engine %s starting <%s>", name.c_str(),
    audio_stream->description_.c_str());
  const std::atomic<bool> & stop = audio_stream->shutdown_flag_;
  std::optional<std::string> error;
  do {
    if ((error = slot_->ensure_ready(stop))) {
      break;
    }
    audio2_stream::TtsEngineSlot::Use use(*slot_, stop);
    if (!use) {
      break;  // Stopped while waiting for another stream to finish with the engine
    }

    // Errors found here are reported in place of the engine's, which may only say it stopped
    std::optional<std::string> stream_error;
    std::optional<SfgRwFormat> r_format;
    auto on_format = [&](const audio2_stream::TtsAudioFormat & format) {
        if (r_format) {
          stream_error = "the engine reported its format more than once";
          return false;
        }
        auto sfg_format = sfg_format_from_tts(format.sample_format);
        if (sfg_format == SFG_INVALID) {
          stream_error = "the engine reported an invalid sample format";
          return false;
        }
        if (auto result = audio_stream->set_source_format(format.samplerate, format.channels)) {
          stream_error = result;
          return false;
        }
        r_format = sfg_format;
        return !stop.load();
      };
    auto on_audio = [&](const void * data, std::size_t frames) {
        if (!r_format) {
          stream_error = "the engine sent audio before its format";
          return false;
        }
        if (auto result = audio_stream->push_source_audio(data, frames, *r_format)) {
          stream_error = result;
          return false;
        }
        return !stop.load();
      };

    auto result = slot_->engine().synthesize(params_, on_format, on_audio, stop);
    error = stream_error ? stream_error : result;
    if (!error && r_format) {
      error = audio_stream->flush_source_audio();
    } else if (!error && !stop.load()) {
      error = "the engine produced no audio";
    }
  } while (false);

  // Errors after a stop are expected, from requests cancelled partway
  if (error && !stop.load()) {
    RCLCPP_ERROR(alog::stream(), "TtsSource: text-to-speech engine %s failed: %s", name.c_str(),
      error->c_str());
  }
  // push to queue one last time to signal end of stream
  audio_stream->push_empty_to_queue();
  RCLCPP_DEBUG(alog::stream(), "Text-to-speech engine %s finished <%s>", name.c_str(),
    audio_stream->description_.c_str());
}

void TtsSource::on_shutdown_requested()
{
  slot_->wake();
}
