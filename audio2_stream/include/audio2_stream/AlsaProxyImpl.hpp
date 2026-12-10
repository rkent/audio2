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

#ifndef AUDIO2_STREAM__ALSAPROXYIMPL_HPP_
#define AUDIO2_STREAM__ALSAPROXYIMPL_HPP_

#include <memory>
#include <string>

#include "audio2_stream/IAudioDeviceProxy.hpp"
#include "audio2_stream/visibility_control.hpp"

// Declared as in <alsa/asoundlib.h>, so users of this header do not need ALSA headers
typedef struct _snd_pcm snd_pcm_t;

/**
 * ALSA implementation of IAudioDeviceProxy that wraps actual ALSA hardware operations.
 * This is used in production code for actual audio I/O on Linux.
 */
class AUDIO2_STREAM_PUBLIC AlsaProxyImpl : public IAudioDeviceProxy
{
public:
  AlsaProxyImpl()
  : alsa_dev_(nullptr), error_str_(""), format_(SampleFormat::Unknown) {}

  ~AlsaProxyImpl() override
  {
    close();
  }

  std::optional<std::string> preopen(
    const std::string & device,
    AudioDirection direction
  ) override;

  std::optional<std::string> open(
    DeviceParams & params,
    AudioDirection direction
  ) override;

  void close() override;

  int write(
    int samples,
    void * data,
    int channels,
    const std::atomic<bool> * shutdown_flag = nullptr
  ) override;

  int read(
    int samples,
    void * data,
    int channels,
    const std::atomic<bool> * shutdown_flag = nullptr
  ) override;

  bool is_open() const override
  {
    return alsa_dev_ != nullptr;
  }

  std::string device_name() const override
  {
    return device_name_;
  }

  std::string get_error() const override
  {
    return error_str_;
  }

  SampleFormat get_format() const override
  {
    return format_;
  }

  long delay_frames() const override;

  snd_pcm_t * get_handle()
  {
    return alsa_dev_;
  }

private:
  snd_pcm_t * alsa_dev_;
  int epipe_count_ = 0;  // recent xrun score for this stream, see alsa_write
  std::string device_name_;
  std::string error_str_;
  SampleFormat format_;
};

#endif  // AUDIO2_STREAM__ALSAPROXYIMPL_HPP_
