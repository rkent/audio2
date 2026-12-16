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
// How early the echo canceller is given the reference, in milliseconds, so that the echo falls
// inside its filter tail: the placements of captured and played audio can each be off by
// EchoReferenceCursor::DEADBAND_MS, and an echo that comes before its reference cannot be
// cancelled. It relies on played audio reaching the reference at least this long before it is
// heard, which a device's buffer gives.
constexpr double ECHO_MARGIN_MS = audio2_stream::EchoReferenceCursor::DEADBAND_MS;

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
  params.channels = audio_stream->channels();
  params.samplerate = audio_stream->samplerate();
  params.format = sample_format_;
  if (period_ms_ > 0.0) {
    params.period_frames = std::max(1L, std::lround(period_ms_ * params.samplerate / 1000.0));
  }
  params.buffer_frames = params.period_frames *
    static_cast<unsigned long>(std::max(buffer_periods_, 2));

  RCLCPP_INFO(alog::stream(),
    "Opening audio device %s for %s of <%s>: channels=%u, samplerate=%u, format=%d, "
    "period=%lu frames, buffer=%lu frames",
    params.device.c_str(), direction == AudioDirection::Playback ? "playback" : "capture",
    audio_stream->description().c_str(), params.channels, params.samplerate,
    static_cast<int>(params.format), params.period_frames, params.buffer_frames);

  const unsigned long asked_period = params.period_frames;
  auto result = proxy_->open(params, direction);
  if (result.has_value()) {
    return result;
  }
  // The backend reports the period and buffer it gave, which can differ from those asked for:
  // ALSA's dsnoop and dmix, for one, use their own unless their configuration sets them
  buffer_frames_ = params.buffer_frames;
  period_frames_ = params.period_frames;
  // A longer period than asked for, as ALSA's dsnoop and dmix give unless configured, makes the
  // device's delay readings coarser (see EchoReferenceCursor) and audio arrive less often. A
  // little shorter or longer is usual: plug converting the rate scales the period with it.
  if (2 * params.period_frames > 3 * asked_period) {
    RCLCPP_INFO(alog::stream(),
      "Audio device %s opened for <%s> with a period of %lu frames (%.1f ms), not the %lu "
      "asked for; buffer %lu frames", params.device.c_str(),
      audio_stream->description().c_str(), params.period_frames,
      1000.0 * static_cast<double>(params.period_frames) / params.samplerate, asked_period,
      params.buffer_frames);
  } else {
    RCLCPP_DEBUG(alog::stream(), "Audio device %s opened with period %lu frames, buffer %lu "
      "frames", params.device.c_str(), params.period_frames, params.buffer_frames);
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
      audio_stream->description().c_str(), static_cast<int>(sample_format_));
  }
  if (audio_stream->samplerate() != static_cast<int>(params.samplerate)) {
    char buffer[256];
    snprintf(buffer, sizeof(buffer), "Error: Requested samplerate %u, got %u from audio device.",
      audio_stream->samplerate(), params.samplerate);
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
  RCLCPP_DEBUG(alog::stream(), "DeviceSink of <%s> started", audio_stream->description().c_str());
  if (audio_stream->stopping()) {
    RCLCPP_DEBUG(alog::stream(), "DeviceSink of <%s> stopped before it began",
      audio_stream->description().c_str());
    return;
  }
  bool done = false;
  while (!done && !audio_stream->stopping()) {
    std::string error_str = proxy_->get_error();
    if (error_str.length() > 0) {
      audio_stream->report_error("Audio device error playing <" +
        audio_stream->description() + ">: " + error_str);
      break;
    }
        // Wait to pop from queue
    audio_stream->wait_for_data();  // Wait until there's something to process
    RCLCPP_DEBUG(alog::frames(), "DeviceSink woke with %zu chunks queued",
      audio_stream->queued_chunks());

    if (!are_parms_fixed_) {
      if (!audio_stream->parms_fixed()) {
        auto fix_result = audio_stream->fix_parms();
        if (fix_result.has_value()) {
          audio_stream->report_error("Error fixing audio parameters for DeviceSink: " +
            *fix_result);
          break;
        }
      }
      if (!audio_stream->parms_fixed()) {
        audio_stream->report_error("Audio parameters still not fixed");
        break;
      }
          // ToDo: vary format depending on sfg format
      sample_format_ = DEFAULT_SAMPLE_FORMAT;

      auto open_result = open(AudioDirection::Playback, audio_stream);
      if (open_result.has_value()) {
        audio_stream->report_error("Failed to open audio device in DeviceSink: " + *open_result);
        // Leave through the common exit, which completes the stream's shutdown. Returning
        // here would leave the stream counted as running forever.
        break;
      }
      // The queue holds float audio, in chunks of queue_frames(); have room for one, so that
      // taking chunks off the queue does not allocate
      chunk_.reserve(static_cast<std::size_t>(audio_stream->queue_frames()) *
        static_cast<std::size_t>(std::max(audio_stream->channels(), 0)) * sizeof(float));
    }

        // empty the queue
    do {
      if (audio_stream->stopping()) {
          // Stopped (e.g. cancelled): discard the rest of the queued audio
        break;
      }
      auto pop_result = audio_stream->pop_chunk(chunk_);
      if (!pop_result) {
        if (audio_stream->end_of_stream()) {
            // Nothing is pushed after end_of_stream_ is set, but audio may have been pushed
            // between the failed pop and setting it
          if (audio_stream->queued_chunks() == 0) {
            done = true;
            break;
          }
          continue;
        }
        break;
      }
      if (chunk_.empty()) {
          // This is the signal to close
        done = true;
        break;
      }
      if (audio_stream->muted()) {
        // Muted by another stream: play silence (all-zero bytes in every sample format)
        std::fill(chunk_.begin(), chunk_.end(), 0);
      }
      RCLCPP_DEBUG(alog::frames(), "DeviceSink writing %zu bytes, %zu chunks left in queue",
        chunk_.size(), audio_stream->queued_chunks());
      // The queue holds float audio (rw_format_)
      const auto * samples = reinterpret_cast<const float *>(chunk_.data());
      int write_result = write_float(samples,
          static_cast<int>(chunk_.size() / sizeof(float)), audio_stream->channels());
      if (write_result < 0) {
        audio_stream->report_error("Error writing to audio device: " + proxy_->get_error());
      } else {
        tap_echo_reference(audio_stream, samples, write_result);
      }
      const std::size_t frame_bytes = audio_stream->channels() * sizeof(float);
      if (chunk_.size() >= frame_bytes) {
        last_frame_.resize(audio_stream->channels());
        std::memcpy(last_frame_.data(), chunk_.data() + chunk_.size() - frame_bytes,
          frame_bytes);
      }
    }  while (true);
  }
  if (are_parms_fixed_ && proxy_->get_error().empty()) {
    fade_out(audio_stream, !done);
  }
    // Push silence to fill the buffer before closing
  int silence_frames = static_cast<int>(buffer_frames_);
  std::vector<float> silence_buffer(
    static_cast<std::size_t>(silence_frames) * std::max(audio_stream->channels(), 0), 0.0f);
  while (silence_frames > 0 && audio_stream->channels() > 0) {
    int written = write_float(silence_buffer.data(), silence_frames * audio_stream->channels(),
        audio_stream->channels());
    // The backends return 0 for unrecoverable errors (e.g. a removed device), so stop on
    // that too, or this loops forever and the stream never completes shutdown.
    if (written <= 0) {
      RCLCPP_ERROR(alog::stream(), "Error writing silence to audio device: %s",
        proxy_->get_error().c_str());
      break;
    }
    tap_echo_reference(audio_stream, silence_buffer.data(), written);
    silence_frames -= written / audio_stream->channels();
  }

  close();
  RCLCPP_DEBUG(alog::stream(), "DeviceSink of <%s> finished", audio_stream->description().c_str());
  audio_stream->shutdown();
  return;
}

void DeviceSink::fade_out(AudioStream * audio_stream, bool stopped)
{
  if (last_frame_.empty()) {
    return;  // Nothing was written
  }
  const int channels = audio_stream->channels();
  std::vector<float> fade;
  std::vector<uint8_t> & chunk = chunk_;
  if (stopped && audio_stream->pop_chunk(chunk) && !chunk.empty() &&
    !audio_stream->muted())
  {
    // Continue with the stream's own audio, fading it out
    const std::size_t frames = std::min<std::size_t>(
      chunk.size() / (channels * sizeof(float)),
      std::max(1, audio_stream->samplerate() * FADE_OUT_MS / 1000));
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
    const std::size_t frames = std::max(1, audio_stream->samplerate() * FADE_OUT_MS / 1000);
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
  // The stream's audio (SFG_RW_FORMAT) arrives here as float
  static_assert(SFG_RW_FORMAT == SFG_FLOAT);
  if (device_rw_format_ == SFG_RW_FORMAT) {
    return proxy_->write(samples, const_cast<float *>(data), channels,
      nullptr);  // No shutdown flag, so that what is written is played out
  }
  device_buffer_.resize(static_cast<std::size_t>(std::max(samples, 0)) *
    sample_size_from_sfg_format(device_rw_format_));
  if (convert_types(SFG_RW_FORMAT, device_rw_format_, data, device_buffer_.data(), samples) !=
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
  const int channels = audio_stream->channels();
  const int samplerate = audio_stream->samplerate();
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
  echo_tap_->set_device_period(period_seconds(samplerate));
  echo_tap_->add(data, frames, channels, samplerate, play_time);
}

void DeviceSource::run(AudioStream * audio_stream)
{
  assert(audio_stream);
  RCLCPP_DEBUG(alog::stream(), "DeviceSource of <%s> started",
    audio_stream->description().c_str());
  std::vector<uint8_t> audio_data;
    // Add capacity to audio_data to hold one queue chunk of audio.
  auto bytes_per_chunk = audio_stream->queue_frames() * audio_stream->channels() *
    sample_size_from_sfg_format(SFG_RW_FORMAT);
  // Size every buffer of the queues this thread feeds now, so that capturing never allocates
  audio_data.reserve(bytes_per_chunk);
  audio_stream->reserve_chunks(bytes_per_chunk);
  const std::size_t copy_frames = static_cast<std::size_t>(audio_stream->queue_frames());
  if (raw_output_.stream) {
    raw_output_.stream->reserve_chunks(copy_frames * audio_stream->channels() * sizeof(float));
  }
  if (reference_output_.stream) {
    reference_output_.stream->reserve_chunks(copy_frames * sizeof(float));  // mono
  }

  while (!audio_stream->stopping()) {
    audio_data.resize(bytes_per_chunk);
    if (!proxy_ || !proxy_->is_open()) {
      RCLCPP_ERROR(alog::stream(), "Cannot capture <%s>: the audio device is not open",
        audio_stream->description().c_str());
      break;
    }
    if (audio_stream->queue_room() == 0) {
            // Queue is full, wait briefly
            // TODO(rkent): How to handle this?
      RCLCPP_DEBUG(alog::frames(), "DeviceSource waiting for space in the audio queue");
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      continue;
    }
    // Read audio in the stream's format (SFG_RW_FORMAT) straight into the chunk; other formats
    // are converted to it
    const int chunk_samples = audio_stream->queue_frames() * audio_stream->channels();
    void * read_buffer = audio_data.data();
    if (device_rw_format_ != SFG_RW_FORMAT) {
      device_buffer_.resize(static_cast<std::size_t>(chunk_samples) *
        sample_size_from_sfg_format(device_rw_format_));
      read_buffer = device_buffer_.data();
    }
    auto read_result = proxy_->read(chunk_samples, read_buffer, audio_stream->channels(),
        &audio_stream->stop_flag());
    if (read_result < 0) {
      RCLCPP_ERROR(alog::stream(), "Error reading from audio device of <%s>: %s",
        audio_stream->description().c_str(), proxy_->get_error().c_str());
      break;
    }
    if (device_rw_format_ != SFG_RW_FORMAT &&
      convert_types(device_rw_format_, SFG_RW_FORMAT, device_buffer_.data(), audio_data.data(),
      read_result) != read_result)
    {
      RCLCPP_ERROR(alog::stream(), "Cannot convert audio from the device's sample format %d",
        static_cast<int>(sample_format_));
      break;
    }
    audio_data.resize(read_result * sample_size_from_sfg_format(SFG_RW_FORMAT));
    if (raw_output_.stream && read_result > 0) {
      push_copy(raw_output_, audio_stream, reinterpret_cast<const float *>(audio_data.data()),
        static_cast<std::size_t>(read_result / audio_stream->channels()), audio_stream->channels());
    }
    if (echo_canceller_ && read_result > 0) {
      cancel_echo(audio_stream, reinterpret_cast<float *>(audio_data.data()),
        static_cast<std::size_t>(read_result / audio_stream->channels()));
    }
    if (!audio_stream->push_chunk(audio_data)) {
            // We should not reach here since we checked write_available above
      audio_stream->count_dropped(audio_data.size() /
        (sizeof(float) * static_cast<std::size_t>(audio_stream->channels())));
      RCLCPP_WARN_THROTTLE(alog::stream(), throttle_clock(), WARN_THROTTLE_MS,
        "Audio queue is full, dropping captured audio for <%s>",
        audio_stream->description().c_str());
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    } else {
      RCLCPP_DEBUG(alog::frames(), "DeviceSource queued %d samples, %zu chunks in queue",
        read_result, audio_stream->queued_chunks());
    }
  }

  // End the stream, whether capture was stopped or failed, so its sink finishes (a MessageSink
  // publishes the end of stream) rather than waiting forever for audio
  audio_stream->end_stream();
  for (auto * output : {&raw_output_, &reference_output_}) {
    if (output->stream) {
      output->stream->end_stream();
    }
  }
  close();
  RCLCPP_DEBUG(alog::stream(), "DeviceSource of <%s> finished",
    audio_stream->description().c_str());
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
  if (audio_stream->samplerate() != options.samplerate ||
    audio_stream->channels() != options.channels)
  {
    RCLCPP_ERROR(alog::stream(),
      "Echo cancellation for <%s> expects audio at %d Hz with %d channels, but the device "
      "gives %d Hz with %d channels; capturing without it",
      audio_stream->description().c_str(), options.samplerate, options.channels,
      audio_stream->samplerate(), audio_stream->channels());
    echo_canceller_.reset();
    echo_reference_.reset();
    return;
  }
  // The frames just read were recorded before those still waiting in the device. Dating them
  // ECHO_MARGIN_MS later reads the reference that much early.
  const long delay = std::max(0L, proxy_->delay_frames());
  const double seconds_ago = static_cast<double>(delay + static_cast<long>(frames)) /
    options.samplerate + (echo_delay_ms_ - ECHO_MARGIN_MS) / 1000.0;
  const auto capture_time = std::chrono::steady_clock::now() -
    std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(seconds_ago));
  bool reanchored = false;
  echo_cursor_.set_device_period(period_seconds(options.samplerate));
  const int64_t start = echo_cursor_.place(echo_reference_->index_at(capture_time), frames,
      options.samplerate, reanchored);
  if (reanchored && echo_cursor_.last_jump() != 0) {
    RCLCPP_WARN_THROTTLE(alog::stream(), throttle_clock(), JUMP_WARN_THROTTLE_MS,
      "Captured audio's timing for <%s> jumped by %.1f ms (an overrun?); echo cancellation will "
      "re-adapt", audio_stream->description().c_str(),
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
  std::vector<uint8_t> & chunk = output.chunk;
  chunk.resize(samples * sizeof(float));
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
  if (!output.stream->push_chunk(chunk)) {
    output.stream->count_dropped(chunk.size() /
      (sizeof(float) * static_cast<std::size_t>(output.stream->channels())));
    RCLCPP_WARN_THROTTLE(alog::stream(), throttle_clock(), WARN_THROTTLE_MS,
      "Audio queue is full, dropping a copy of the captured audio of <%s> for <%s>",
      audio_stream->description().c_str(), output.stream->description().c_str());
  }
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
  const std::size_t window = static_cast<std::size_t>(audio_stream->samplerate()) *
    audio_stream->channels();
  if (clip_samples_ < window) {
    return;
  }
  const double fraction = static_cast<double>(clip_count_) / clip_samples_;
  if (fraction > CLIP_WARN_FRACTION) {
    RCLCPP_WARN_THROTTLE(alog::stream(), throttle_clock(), CLIP_WARN_THROTTLE_MS,
      "The microphone of <%s> is clipping (%.1f%% of samples at full scale), so echo "
      "cancellation cannot remove the echo: lower the capture gain or the speaker volume",
      audio_stream->description().c_str(), 100.0 * fraction);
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
      audio_stream->report_error("Cannot open file <" + file_path_ + ">: " + *open_result);
      break;
    }
    auto fix_result = audio_stream->fix_parms();
    if (fix_result.has_value()) {
      audio_stream->report_error("Error fixing audio parameters for file <" + file_path_ +
        ">: " + *fix_result);
      break;
    }
    audio_stream->process_fileh(sndfileh_, loop_);
  } while (false);

      // push to queue one last time to signal end of stream
  audio_stream->end_stream();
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

    // Messages will be sent at a constant rate based on samplerate and buffer size.
  auto duration = std::chrono::microseconds(static_cast<int64_t>(1'000'000.0 *
      audio_stream->queue_frames() / (audio_stream->samplerate())));
  auto next_time = std::chrono::steady_clock::now();

    // Wait to pop from queue. After the first, we rely on time only.
  audio_stream->wait_for_data();  // Wait until there's something to process

  bool done = false;
  while (!done) {
        // Send a single chunk as a message
    if (audio_stream->pop_chunk(audio_data)) {
      if (audio_data.empty()) {
            // The source signals end of stream with an empty buffer
        break;
      }

            // Create and populate the AudioChunk message
      auto message = std::make_unique<audio2_stream_msgs::msg::AudioChunk>();
      message->stream.handle = handle_;
      message->stream.description = description_;
      message->stream.volume = 1.0f;       // Placeholder volume
      message->stream.sequence = ++sequence_number;
      message->header.stamp = now();
      message->header.frame_id = frame_id_;
      message->stream.uuid = uuid;

      // The queue holds float audio (SFG_RW_FORMAT). An encoding failure ends the stream: the
      // end of stream is still published below, so that subscribers do not wait for more.
      static_assert(SFG_RW_FORMAT == SFG_FLOAT);
      const std::size_t frames = audio_data.size() /
        (sizeof(float) * static_cast<std::size_t>(audio_stream->channels()));
      if (auto err = audio2_stream::encode_chunk_audio(
          reinterpret_cast<const float *>(audio_data.data()), frames, audio_stream->channels(),
          audio_stream->samplerate(), encoding_, *message))
      {
        RCLCPP_ERROR(alog::stream(), "Cannot encode audio chunk of <%s>: %s",
          audio_stream->description().c_str(), err->c_str());
        break;
      }

            // Publish the message
      publisher_->publish(std::move(message));

      RCLCPP_DEBUG(alog::frames(), "MessageSink sent chunk %u of %zu bytes", sequence_number,
        audio_data.size());
    } else {
            // No data available. Maybe shutdown was requested.
      if (audio_stream->stopping()) {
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
  message->stream.handle = handle_;
  message->stream.description = description_;
  message->stream.volume = 1.0f;   // Placeholder volume
  message->stream.sequence = message->stream.SEQUENCE_EOS;
  message->header.stamp = now();
  message->header.frame_id = frame_id_;
  message->stream.uuid = uuid;

  publisher_->publish(std::move(message));

  RCLCPP_DEBUG(alog::stream(), "Finished sending <%s> to topic %s", description_.c_str(),
    topic_.c_str());
}

void AudioStream::feed_chunk(const audio2_stream_msgs::msg::AudioChunk & message)
{
  RCLCPP_DEBUG(alog::frames(), "Stream received chunk %u of %zu bytes",
    message.stream.sequence, message.data.size());
  if (message.stream.sequence == message.stream.SEQUENCE_EOS) {
    RCLCPP_DEBUG(alog::stream(), "Received end of stream for <%s>",
      description().c_str());
    // Let the sink play out the queued audio and then shut the stream down on its own
    // thread. Calling shutdown() here would block the executor until playback ends.
    end_stream();
    return;
  }

  audio2_stream::DecodedAudio audio;
  if (auto err = audio2_stream::decode_chunk_audio(message, audio)) {
    RCLCPP_ERROR(alog::stream(), "Cannot decode chunk %u of <%s>: %s", message.stream.sequence,
      description().c_str(), err->c_str());
    return;
  }

  // Queued in pieces of a queue chunk each, in the sink's format
  const auto w_format = (sink_) ? sink_->rw_format_ : SFG_RW_FORMAT;
  const std::size_t piece_samples = static_cast<std::size_t>(queue_frames_) * audio.channels;
  std::vector<uint8_t> w_buffer;
  for (std::size_t offset = 0;
    offset < audio.samples.size() && !shutdown_flag_.load();
    offset += piece_samples)
  {
    const int samples_read = static_cast<int>(
      std::min(piece_samples, audio.samples.size() - offset));
    w_buffer.resize(static_cast<std::size_t>(samples_read) * sample_size_from_sfg_format(w_format));
    int samples_converted = convert_types(SFG_FLOAT, w_format, audio.samples.data() + offset,
      w_buffer.data(), samples_read);
    if (samples_converted < 0) {
      RCLCPP_ERROR(alog::stream(), "Error converting audio data for streaming: %d",
        samples_converted);
      break;
    } else if (samples_converted != samples_read) {
      RCLCPP_ERROR(alog::stream(), "Mismatch in converted samples count: expected %d, got %d",
        samples_read, samples_converted);
      break;
    }

        // Try to push to the queue without blocking.
        // If the queue is full, drop this chunk to avoid blocking the ROS2 executor.
        // Blocking here would prevent other callbacks from running and cause message delivery
        // delays.
    if (!enqueue(w_buffer.data(), w_buffer.size())) {
      count_dropped(static_cast<uint64_t>(samples_read / audio.channels));
      RCLCPP_WARN_THROTTLE(alog::stream(), throttle_clock(), WARN_THROTTLE_MS,
        "Audio queue is full, dropping audio chunk of <%s>", description().c_str());
            // TODO(rkent): move this to another thread to avoid blocking the callback?
            // Still notify in case the consumer is waiting
      data_available_.store(true);
      data_available_.notify_one();
      continue;
    }
    RCLCPP_DEBUG(alog::frames(), "Stream queued %d samples, %zu chunks in queue",
      samples_converted, queue_.read_available());
    data_available_.store(true);
    data_available_.notify_one();
  }
}


bool AudioStream::has_source() const
{
  return source_ != nullptr;
}

std::optional<std::string> AudioStream::file_path() const
{
  if (const auto * file_source = dynamic_cast<const SndFileSource *>(source_.get())) {
    return file_source->file_path();
  }
  return std::nullopt;
}

std::size_t AudioStream::queue_room() const
{
  // Called by the producer, which takes buffers from free_
  return free_.read_available();
}

bool AudioStream::enqueue(const uint8_t * data, std::size_t size)
{
  ChunkIndex index = 0;
  if (!free_.pop(index)) {
    return false;
  }
  // Within the buffer's capacity, assign() copies without allocating
  chunks_[index].assign(data, data + size);
  chunk_queued_ = true;
  // queue_ holds every buffer, so there is always room
  queue_.push(index);
  return true;
}

void AudioStream::reserve_chunks(std::size_t bytes)
{
  if (chunk_queued_) {
    return;
  }
  // No chunk has been queued, so every buffer is the producer's
  for (auto & chunk : chunks_) {
    chunk.reserve(bytes);
  }
}

bool AudioStream::push_chunk(const std::vector<uint8_t> & chunk)
{
  const bool pushed = enqueue(chunk.data(), chunk.size());
  // Wake the sink even when the chunk was dropped, so that it empties the queue
  data_available_.store(true);
  data_available_.notify_one();
  return pushed;
}

void AudioStream::wait_for_data()
{
  data_available_.wait(false);
  data_available_.store(false);
}

bool AudioStream::pop_chunk(std::vector<uint8_t> & chunk)
{
  ChunkIndex index = 0;
  if (!queue_.pop(index)) {
    return false;
  }
  // Within chunk's capacity, assign() copies without allocating
  chunk.assign(chunks_[index].begin(), chunks_[index].end());
  free_.push(index);
  return true;
}

std::size_t AudioStream::queued_chunks() const
{
  return queue_.read_available();
}

std::optional<std::string> AudioStream::start()
{
  // Do an initial check to make sure source and sink are compatible before starting threads
  auto merge_parms_result = merge_parms();
  if (merge_parms_result.has_value()) {
    return merge_parms_result;
  }
  RCLCPP_DEBUG(alog::stream(), "Starting threads of <%s>", description_.c_str());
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
    report_error("Sink of <" + description_ + "> failed: " + e.what());
    shutdown();
  } catch (...) {
    report_error("Sink of <" + description_ + "> failed: unknown exception");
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
    report_error("Source of <" + description_ + "> failed: " + e.what());
    end_stream();
  } catch (...) {
    report_error("Source of <" + description_ + "> failed: unknown exception");
    end_stream();
  }
  source_done_.store(true);
  source_done_.notify_all();
}

std::optional<std::string> AudioStream::error() const
{
  std::lock_guard<std::mutex> lock(error_mutex_);
  return error_;
}

void AudioStream::report_error(const std::string & error)
{
  RCLCPP_ERROR(alog::stream(), "%s", error.c_str());
  if (stopping()) {
    return;  // Stopped on request: errors from cutting the audio short are expected
  }
  std::lock_guard<std::mutex> lock(error_mutex_);
  if (!error_) {
    error_ = error;
  }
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
  RCLCPP_DEBUG(alog::stream(), "Reading <%s>: %lld frames, file format 0x%X",
    description_.c_str(), static_cast<long long>(fileh.frames()), fileh.format());

  // libsndfile converts any file format to float, as the stream's queue holds
  std::vector<float> buffer(static_cast<std::size_t>(queue_frames_) * fileh.channels());
  std::optional<std::string> error;
  while (!shutdown_flag_.load() && !error) {
    const sf_count_t frames = fileh.readf(buffer.data(), queue_frames_);
    if (frames <= 0) {
      break;  // End of file
    }
    error = push_source_audio(buffer.data(), static_cast<std::size_t>(frames), SFG_FLOAT);
  }
  if (!error) {
    error = flush_source_audio();  // Discards the partial chunk once shutdown is requested
  }
  if (error) {
    report_error("Cannot play <" + description_ + ">: " + *error);
  }
}

void AudioStream::loop_fileh(SndfileHandle & fileh)
{
  const int channels = fileh.channels();
  const sf_count_t length = fileh.frames();
  if (length <= 0) {
    report_error("Cannot loop <" + description_ + ">: the file has no audio");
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
    report_error("Cannot loop <" + description_ + ">: cannot read or seek in the file");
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
    report_error("Cannot loop <" + description_ + ">: " + *error);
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
  auto w_format = (sink_) ? sink_->rw_format_ : SFG_RW_FORMAT;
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
  // Set above, and nothing below resets it
  auto & next_time = *source_next_time_;

  // These sources are not real time, so when the queue is full, wait for room rather than drop
  // the chunk: a sink that falls behind (a device slow to start, say) only delays the audio.
  // The sink sets shutdown_flag_ if it stops, which ends the wait.
  int frames = samples / channels_;
  const auto chunk_duration = std::chrono::microseconds(
    static_cast<int64_t>(1'000'000.0 * frames / samplerate_));
  while (!enqueue(w_buffer.data(), w_buffer.size())) {
    if (shutdown_flag_.load()) {
      return std::nullopt;
    }
    RCLCPP_DEBUG_THROTTLE(alog::stream(), throttle_clock(), WARN_THROTTLE_MS,
      "Audio queue of <%s> is full, waiting for room", description_.c_str());
    data_available_.store(true);
    data_available_.notify_one();
    std::this_thread::sleep_for(chunk_duration / 2);
  }
  RCLCPP_DEBUG(alog::frames(), "Source queued %d samples, %zu chunks in queue",
    samples_converted, queue_.read_available());
  data_available_.store(true);
  data_available_.notify_one();

  next_time += chunk_duration;
  std::this_thread::sleep_until(next_time);
  return std::nullopt;
}

void AudioStream::end_stream()
{
  // The end marker: an empty chunk
  if (!enqueue(nullptr, 0)) {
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
    audio_stream->description().c_str());
  const std::atomic<bool> & stop = audio_stream->stop_flag();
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
    audio_stream->report_error("TtsSource: text-to-speech engine " + name + " failed: " + *error);
  }
  // push to queue one last time to signal end of stream
  audio_stream->end_stream();
  RCLCPP_DEBUG(alog::stream(), "Text-to-speech engine %s finished <%s>", name.c_str(),
    audio_stream->description().c_str());
}

void TtsSource::on_shutdown_requested()
{
  slot_->wake();
}
