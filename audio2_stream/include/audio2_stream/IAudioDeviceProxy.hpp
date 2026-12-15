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

#ifndef AUDIO2_STREAM__IAUDIODEVICEPROXY_HPP_
#define AUDIO2_STREAM__IAUDIODEVICEPROXY_HPP_

#include <atomic>
#include <memory>
#include <optional>
#include <string>
#include "audio2_stream/config.hpp"
#include "audio2_stream/visibility_control.hpp"

enum class AudioDirection
{
  Playback,
  Capture
};

/**
 * Requested audio device configuration. open() may adjust these to what the device accepted.
 * Sample formats are backend-neutral SampleFormat values (see sample_format.hpp).
 */
struct DeviceParams
{
  std::string device = DEFAULT_DEVICE_NAME;
  unsigned int channels = DEFAULT_CHANNELS;
  unsigned int samplerate = DEFAULT_SAMPLERATE;
  SampleFormat format = DEFAULT_SAMPLE_FORMAT;
  unsigned long period_frames = DEVICE_PERIOD_SIZE;
  unsigned long buffer_frames = DEVICE_BUFFER_SIZE;
};

/**
 * Interface for audio device operations, implemented per platform backend
 * (AlsaProxyImpl on Linux, WasapiProxyImpl on Windows, CoreAudioProxyImpl on macOS).
 * This abstraction also allows for mocking and testing of device-dependent code.
 */
class AUDIO2_STREAM_PUBLIC IAudioDeviceProxy
{
public:
  virtual ~IAudioDeviceProxy() = default;

    /**
     * Acquire the device early, before its parameters are known, to reduce latency of open().
     * \param device    Device name.
     * \param direction Playback or capture.
     * \return          Optional error string if the device cannot be acquired.
     */
  virtual std::optional<std::string> preopen(const std::string & device, AudioDirection direction)
  {
    (void)device;
    (void)direction;
    return std::nullopt;
  }

    /**
     * Open the audio device with specified parameters.
     * \param params    Device parameters (may be modified by implementation).
     * \param direction Playback or capture.
     * \return          Optional error string if opening fails.
     */
  virtual std::optional<std::string> open(DeviceParams & params, AudioDirection direction) = 0;

    /**
     * Close the device, draining any queued playback.
     */
  virtual void close() = 0;

    /**
     * Write audio data to the device, in the sample format chosen by open() (get_format()).
     * \param samples      Number of samples (frames * channels) to write.
     * \param data         Pointer to audio data buffer.
     * \param channels     Number of audio channels.
     * \param shutdown_flag Pointer to shutdown flag (optional).
     * \return             Number of samples written, or negative error code.
     */
  virtual int write(
    int samples,
    void * data,
    int channels,
    const std::atomic<bool> * shutdown_flag = nullptr
  ) = 0;

    /**
     * Read audio data from the device, in the sample format chosen by open() (get_format()).
     * \param samples      Number of samples (frames * channels) to read.
     * \param data         Pointer to buffer for audio data.
     * \param channels     Number of audio channels.
     * \param shutdown_flag Pointer to shutdown flag (optional).
     * \return             Number of samples read, or negative error code.
     */
  virtual int read(
    int samples,
    void * data,
    int channels,
    const std::atomic<bool> * shutdown_flag = nullptr
  ) = 0;

    /**
     * \return true if the device is open (or pre-opened) and usable.
     */
  virtual bool is_open() const = 0;

    /**
     * \return Name of the device this proxy was opened or pre-opened with.
     */
  virtual std::string device_name() const = 0;

    /**
     * Get error string from last operation.
     * \return Error string, or empty string if no error.
     */
  virtual std::string get_error() const = 0;

    /**
     * Frames between the application and the speaker or microphone: for playback, frames
     * written but not yet played; for capture, frames recorded but not yet read.
     * \return Frames, or -1 if the backend cannot tell.
     */
  virtual long delay_frames() const
  {
    return -1;
  }

    /**
     * Get the current format being used.
     * \return Sample format.
     */
  virtual SampleFormat get_format() const = 0;
};

/**
 * Create the audio device proxy for this platform's backend.
 * Defined by the compiled backend: AlsaProxyImpl.cpp (Linux), WasapiProxyImpl.cpp (Windows) or
 * CoreAudioProxyImpl.cpp (macOS).
 */
AUDIO2_STREAM_PUBLIC
std::unique_ptr<IAudioDeviceProxy> make_default_device_proxy();

#endif  // AUDIO2_STREAM__IAUDIODEVICEPROXY_HPP_
