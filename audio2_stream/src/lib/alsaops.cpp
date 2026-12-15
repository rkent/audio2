// Copyright (c) 2025 R. Kent James <kent@caspia.com>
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

#include "alsaops.hpp"

#include <cstring>
#include <atomic>
#include <string>
#include <optional>
#include <cstdio>
#include <cstdarg>

#include "audio2_stream/logging.hpp"
#include "rclcpp/rclcpp.hpp"
#include "format.hpp"

namespace
{

namespace alog = audio2_stream::logging;

// Write frames, recovering from xruns. epipe_count is the caller's per-stream score of
// recent xruns: it decays by 1 per call and rises by 100 per xrun, and a further xrun while it
// is above 140 gives up and returns -EPIPE.
template<typename T>
int alsa_write_frames(
  snd_pcm_t * alsa_dev, T * data, int frames, int channels,
  const std::atomic<bool> * shutdown_flag, int & epipe_count)
{
  int total = 0;
  int retval;

  if (epipe_count > 0) {
    epipe_count--;
  }

  while (total < frames) {
          // Check if shutdown has been requested
    if (shutdown_flag && shutdown_flag->load()) {
      break;
    }

    retval = snd_pcm_writei (alsa_dev, data + total * channels, frames - total);

    if (retval > 0) {
      total += retval;
      if (total == frames) {
        return total;
      }

      continue;
    }

    switch (retval) {
      case 0:
        if (snd_pcm_state(alsa_dev) == SND_PCM_STATE_PREPARED) {
                  // I don't understand why we get here, but for some reason the card refuses
                  // to start
                  // unless we explicitly start it.
          snd_pcm_start (alsa_dev);
        } else {
          RCLCPP_DEBUG(alog::frames(), "alsa_write: wrote zero frames");
        }
        continue;
      case -EAGAIN:
        RCLCPP_DEBUG(alog::frames(), "alsa_write: EAGAIN");
        continue;
        break;

      case -EPIPE:
        // An underrun: the device ran out of audio, which is heard as a gap or click
        RCLCPP_WARN(alog::device(), "ALSA playback underrun (xrun score %d)", epipe_count);
        if (epipe_count > 140) {
          return retval;
        }
        epipe_count += 100;

        snd_pcm_prepare (alsa_dev);
        break;

      case -EBADFD:
        RCLCPP_ERROR(alog::device(), "alsa_write: bad PCM state");
        return 0;
        break;

  #if defined ESTRPIPE && ESTRPIPE != EPIPE
      case -ESTRPIPE:
        RCLCPP_ERROR(alog::device(), "alsa_write: suspend event");
        return 0;
        break;
  #endif

      case -EIO:
        RCLCPP_ERROR(alog::device(), "alsa_write: EIO");
        return 0;

      default:
        RCLCPP_ERROR(alog::device(), "alsa_write: %s", snd_strerror(retval));
        return 0;
        break;
    }            /* switch */
  }          /* while */

  return total;
} /* alsa_write_frames */


}  // namespace

int alsa_write(
  int samples, snd_pcm_t * alsa_dev, void * data, int channels,
  snd_pcm_format_t alsa_format, const std::atomic<bool> * shutdown_flag, int & epipe_count)
{
  if (channels <= 0) {
    return -2;
  } else if (samples <= 0) {
    return 0;
  }
  int frames = samples / channels;
  if (alsa_format == SND_PCM_FORMAT_S16) {
    return channels * alsa_write_frames(alsa_dev, reinterpret_cast<short *>(data), frames, channels,
      shutdown_flag, epipe_count);
  } else if (alsa_format == SND_PCM_FORMAT_S32) {
    return channels * alsa_write_frames(alsa_dev, reinterpret_cast<int *>(data), frames, channels,
      shutdown_flag, epipe_count);
  } else if (alsa_format == SND_PCM_FORMAT_FLOAT) {
    return channels * alsa_write_frames(alsa_dev, reinterpret_cast<float *>(data), frames, channels,
      shutdown_flag, epipe_count);
  } else if (alsa_format == SND_PCM_FORMAT_FLOAT64) {
    return channels * alsa_write_frames(alsa_dev, reinterpret_cast<double *>(data), frames,
      channels, shutdown_flag, epipe_count);
  } else {
    return -1;
  }
}

// Macro definitions for alsa_open
#define _S(cstr) std::string(cstr)
// We allow either a std::string or a const char* to be passed in as estr
#define ECALL(func, estr, ...) \
  if ((err = func(__VA_ARGS__)) < 0) { \
    error_str = audio2_stream::format("alsa_open error: {} ({})", estr, snd_strerror (err)); \
    continue; \
  }

std::optional<std::string>
alsa_open(AlsaHwParams & hw_vals, AlsaSwParams & sw_vals, snd_pcm_t *& alsa_dev)
{
  auto requested_hw_vals = hw_vals;   // Copy for reporting
  const char * device = hw_vals.device;
  // alsa_dev may be a pre-opened handle (see AlsaProxyImpl::preopen), which is reused below
  snd_pcm_hw_params_t *hw_params;
  snd_pcm_sw_params_t *sw_params;

  int err;

    // Sometimes open fails with a requested format, but succeeds with a different one.
  std::string error_str;
  // The first failure that is not the format's: what is wrong when no format works. A device
  // that takes too few channels, say, fails at the format with the formats it does not take,
  // and at the channels with those it does, so the last failure need not be the reason.
  std::string other_error;
  const char * format_error = "cannot set sample format";
  auto note_error = [&]() {
      if (other_error.empty() && error_str.find(format_error) == std::string::npos) {
        other_error = error_str;
      }
    };
  for (snd_pcm_format_t format : {hw_vals.format, SND_PCM_FORMAT_S32, SND_PCM_FORMAT_S16,
      SND_PCM_FORMAT_FLOAT})
  {
    if (error_str.length() > 0) {
      note_error();
      RCLCPP_DEBUG(alog::device(), "alsa_open failed (%s), retrying with format %d",
        error_str.c_str(), format);
      error_str.clear();
      hw_vals = requested_hw_vals;       // Reset to requested values
    }
    hw_vals.format = format;
    if (!alsa_dev) {
      ECALL(snd_pcm_open, _S("cannot open audio device ") + _S(device), &alsa_dev, device,
        hw_vals.direction, 0);
    }
    snd_pcm_hw_params_alloca (&hw_params);

    ECALL(snd_pcm_hw_params_any, "cannot initialize hardware parameter structure", alsa_dev,
      hw_params);
    ECALL(snd_pcm_hw_params_set_access, "cannot set access type", alsa_dev, hw_params,
      hw_vals.access);
    ECALL(snd_pcm_hw_params_set_format, format_error, alsa_dev, hw_params, format);
    ECALL(snd_pcm_hw_params_set_rate_near, "cannot set sample rate", alsa_dev, hw_params,
      &hw_vals.samplerate, nullptr);
    ECALL(snd_pcm_hw_params_set_channels,
      audio2_stream::format("cannot set channel count to {}", hw_vals.channels), alsa_dev,
      hw_params, hw_vals.channels);
    ECALL(snd_pcm_hw_params_set_period_size_near, "cannot set period size", alsa_dev, hw_params,
      &hw_vals.period_size, nullptr);
    if (hw_vals.buffer_size < hw_vals.period_size * 2) {
      hw_vals.buffer_size = hw_vals.period_size * 2;
    }
    ECALL(snd_pcm_hw_params_set_buffer_size_near, "cannot set buffer size", alsa_dev, hw_params,
      &hw_vals.buffer_size);
    ECALL(snd_pcm_hw_params, "cannot install hw params", alsa_dev, hw_params);

    // Start playback once half the buffer granted is filled, as the other backends do
    sw_vals.start_threshold = hw_vals.buffer_size / 2;
    snd_pcm_sw_params_alloca(&sw_params);
    ECALL(snd_pcm_sw_params_current, "snd_pcm_sw_params_current", alsa_dev, sw_params);
    ECALL(snd_pcm_sw_params_set_start_threshold, "cannot set start threshold", alsa_dev, sw_params,
      sw_vals.start_threshold);
    ECALL(snd_pcm_sw_params_set_stop_threshold, "cannot set stop threshold", alsa_dev, sw_params,
      sw_vals.stop_threshold);
    ECALL(snd_pcm_sw_params_set_silence_size, "cannot set silence size", alsa_dev, sw_params,
      sw_vals.silence_size);
    ECALL(snd_pcm_sw_params_set_silence_threshold, "cannot set silence threshold", alsa_dev,
      sw_params, sw_vals.silence_threshold);
    ECALL(snd_pcm_sw_params, "cannot install sw params", alsa_dev, sw_params);
    snd_pcm_reset (alsa_dev);
    if (error_str.empty()) {
      break;
    }
  }
  if (error_str.empty()) {
    if (hw_vals.format != requested_hw_vals.format) {
      RCLCPP_DEBUG(alog::device(), "Requested ALSA format %d not available, using %d instead",
        requested_hw_vals.format, hw_vals.format);
    }
    if (hw_vals.samplerate != requested_hw_vals.samplerate) {
      RCLCPP_WARN(alog::device(), "Requested ALSA samplerate %u not available, using %u instead",
        requested_hw_vals.samplerate, hw_vals.samplerate);
    }
    if (hw_vals.period_size != requested_hw_vals.period_size) {
      RCLCPP_DEBUG(alog::device(),
        "Requested ALSA period size %lu not available, using %lu instead",
        requested_hw_vals.period_size, hw_vals.period_size);
    }
    if (hw_vals.buffer_size != requested_hw_vals.buffer_size) {
      RCLCPP_DEBUG(alog::device(),
        "Requested ALSA buffer size %lu not available, using %lu instead",
        requested_hw_vals.buffer_size, hw_vals.buffer_size);
    }
    return std::nullopt;
  }
  if (alsa_dev) {
    snd_pcm_close (alsa_dev);
  }
  note_error();
  return other_error.empty() ? error_str : other_error;
} /* alsa_open */

namespace
{

// Read frames, recovering from xruns; epipe_count works as in alsa_write_frames.
template<typename T>
int alsa_read_frames(
  snd_pcm_t * alsa_dev, T * data, int frames, int channels,
  const std::atomic<bool> * shutdown_flag, int & epipe_count)
{
  int total = 0;
  int retval;

  if (epipe_count > 0) {
    epipe_count--;
  }

  while (total < frames) {
          // Check if shutdown has been requested
    if (shutdown_flag && shutdown_flag->load()) {
      break;
    }

    retval = snd_pcm_readi(alsa_dev, data + total * channels, frames - total);

    if (retval > 0) {
      total += retval;
      if (total == frames) {
        return total;
      }
      continue;
    }

    switch (retval) {
      case 0:
        continue;
      case -EAGAIN:
        RCLCPP_DEBUG(alog::frames(), "alsa_read: EAGAIN");
        continue;
        break;

      case -EPIPE:
        if (epipe_count > 0) {
          RCLCPP_WARN(alog::device(), "ALSA capture overrun (xrun score %d)", epipe_count);
          if (epipe_count > 140) {
            return retval;
          }
        }
        epipe_count += 100;
        snd_pcm_prepare (alsa_dev);
        break;

      case -EBADFD:
        RCLCPP_ERROR(alog::device(), "alsa_read: bad PCM state");
        return 0;
        break;

      default:
        RCLCPP_ERROR(alog::device(), "alsa_read: %s", snd_strerror(retval));
        return 0;
        break;
    }            /* switch */
  }          /* while */

  return total;
} /* alsa_read_frames */


}  // namespace

int alsa_read(
  int samples, snd_pcm_t * alsa_dev, void * data, int channels,
  snd_pcm_format_t alsa_format, const std::atomic<bool> * shutdown_flag, int & epipe_count)
{
  int frames = samples / channels;
  if (alsa_format == SND_PCM_FORMAT_S16) {
    return channels * alsa_read_frames(alsa_dev, reinterpret_cast<short *>(data), frames, channels,
      shutdown_flag, epipe_count);
  } else if (alsa_format == SND_PCM_FORMAT_S32) {
    return channels * alsa_read_frames(alsa_dev, reinterpret_cast<int *>(data), frames, channels,
      shutdown_flag, epipe_count);
  } else if (alsa_format == SND_PCM_FORMAT_FLOAT) {
    return channels * alsa_read_frames(alsa_dev, reinterpret_cast<float *>(data), frames, channels,
      shutdown_flag, epipe_count);
  } else if (alsa_format == SND_PCM_FORMAT_FLOAT64) {
    return channels * alsa_read_frames(alsa_dev, reinterpret_cast<double *>(data), frames, channels,
      shutdown_flag, epipe_count);
  } else {
    return -1;
  }
}
