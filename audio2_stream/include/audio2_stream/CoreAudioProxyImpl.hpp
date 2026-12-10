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

#ifndef AUDIO2_STREAM__COREAUDIOPROXYIMPL_HPP_
#define AUDIO2_STREAM__COREAUDIOPROXYIMPL_HPP_

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "audio2_stream/IAudioDeviceProxy.hpp"
#include "audio2_stream/visibility_control.hpp"

/**
 * Layout of a sample format as presented to Core Audio (linear PCM, native byte order).
 */
struct CoreAudioSampleFormat
{
  bool is_float;                 // IEEE float, otherwise signed integer PCM
  unsigned short container_bits;  // bits per sample in memory
  unsigned short valid_bits;     // significant bits within the container (low-aligned)
};

/**
 * Map a sample format to its Core Audio layout.
 * \return The layout, or std::nullopt if the format is not supported by this backend.
 */
AUDIO2_STREAM_PUBLIC
std::optional<CoreAudioSampleFormat> coreaudio_sample_format(SampleFormat format);

/**
 * Core Audio (macOS) implementation of IAudioDeviceProxy, using Audio Queue Services.
 * The audio queue converts sample rate, channel count and sample format to the device's,
 * so any requested stream parameters are accepted, like ALSA's plug devices.
 *
 * Device names: "default" selects the system default device for the direction. Any other
 * name matches a device UID exactly, or a case-insensitive substring of a device's name
 * (e.g. "MacBook Pro Speakers", "USB Audio").
 */
class AUDIO2_STREAM_PUBLIC CoreAudioProxyImpl : public IAudioDeviceProxy
{
public:
  CoreAudioProxyImpl();
  virtual ~CoreAudioProxyImpl();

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

  bool is_open() const override;

  std::string device_name() const override
  {
    return device_name_;
  }

  std::string get_error() const override;

  SampleFormat get_format() const override
  {
    return format_;
  }

  /**
   * List the names of the devices that have streams for a direction.
   */
  static std::vector<std::string> list_device_names(AudioDirection direction);

  struct Impl;  // Holds the audio queue, keeping Core Audio headers out of this header

private:
  std::unique_ptr<Impl> impl_;
  std::string device_name_;
  SampleFormat format_;

  std::optional<std::string> resolve_device(const std::string & device, AudioDirection direction);
  int fail(const std::string & message);
};

#endif  // AUDIO2_STREAM__COREAUDIOPROXYIMPL_HPP_
