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

#include "audio2_stream/CoreAudioProxyImpl.hpp"

#include <AudioToolbox/AudioToolbox.h>
#include <CoreAudio/CoreAudio.h>
#include <CoreFoundation/CoreFoundation.h>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <thread>

#include "audio2_stream/logging.hpp"

std::unique_ptr<IAudioDeviceProxy> make_default_device_proxy()
{
  return std::make_unique<CoreAudioProxyImpl>();
}

namespace
{

// kAudioObjectPropertyElementMain, which needs a macOS 12 SDK under that name
const AudioObjectPropertyElement ELEMENT_MAIN = 0;
// Audio queue buffers cycled between this proxy and Core Audio
const int NUM_QUEUE_BUFFERS = 3;
// Smallest audio queue buffer, in frames
const unsigned long MIN_QUEUE_BUFFER_FRAMES = 256;
// Wait on the buffer condition this long before re-checking the shutdown flag
const auto WAIT_INTERVAL = std::chrono::milliseconds(100);
// A started queue that makes no progress for this long has lost its device
const auto STALL_TIMEOUT = std::chrono::seconds(2);
// Extra time allowed for playback to drain beyond the buffered duration
const int DRAIN_MARGIN_MS = 500;
// Captured audio kept for read(), in seconds; older audio is dropped if read() falls behind
const unsigned int CAPTURE_PENDING_SECONDS = 1;

const char * direction_name(AudioDirection direction)
{
  return direction == AudioDirection::Capture ? "capture" : "playback";
}

std::string to_lower(std::string str)
{
  std::transform(str.begin(), str.end(), str.begin(),
    [](unsigned char c) {return static_cast<char>(std::tolower(c));});
  return str;
}

std::string status_message(OSStatus status)
{
  switch (status) {
    case kAudioFormatUnsupportedDataFormatError: return "unsupported audio format";
    case kAudioQueueErr_InvalidDevice: return "invalid audio device";
    case kAudioQueueErr_CannotStart: return "cannot start the audio queue";
    case kAudioQueueErr_InvalidRunState: return "audio queue is in the wrong state";
    case kAudioQueueErr_BufferEmpty: return "audio queue buffer is empty";
    case kAudioHardwareBadDeviceError: return "audio device was removed or is unavailable";
    case kAudioHardwareNotRunningError: return "audio hardware is not running";
    case kAudioHardwareIllegalOperationError: return "operation not permitted by the device";
    case kAudioHardwareUnknownPropertyError: return "unknown property";
    case kAudioDevicePermissionsError: return "permission denied";
    default: break;
  }
  // Many Core Audio errors are four-character codes
  char code[5];
  UInt32 big = CFSwapInt32HostToBig(static_cast<UInt32>(status));
  std::memcpy(code, &big, 4);
  code[4] = '\0';
  if (std::all_of(code, code + 4, [](unsigned char c) {return std::isprint(c);})) {
    return std::string("error '") + code + "'";
  }
  return "error " + std::to_string(status);
}

std::string status_error(const std::string & context, OSStatus status)
{
  return "Core Audio " + context + ": " + status_message(status) + " (" +
         std::to_string(status) + ")";
}

std::string cfstring_to_utf8(CFStringRef str)
{
  if (!str) {
    return std::string();
  }
  CFIndex length = CFStringGetLength(str);
  CFIndex max_size = CFStringGetMaximumSizeForEncoding(length, kCFStringEncodingUTF8) + 1;
  std::string result(static_cast<size_t>(max_size), '\0');
  if (!CFStringGetCString(str, result.data(), max_size, kCFStringEncodingUTF8)) {
    return std::string();
  }
  result.resize(std::strlen(result.c_str()));
  return result;
}

std::string device_string_property(AudioObjectID device, AudioObjectPropertySelector selector)
{
  AudioObjectPropertyAddress address{selector, kAudioObjectPropertyScopeGlobal, ELEMENT_MAIN};
  CFStringRef value = nullptr;
  UInt32 size = sizeof(value);
  if (AudioObjectGetPropertyData(device, &address, 0, nullptr, &size, &value) != noErr || !value) {
    return std::string();
  }
  std::string result = cfstring_to_utf8(value);
  CFRelease(value);
  return result;
}

// Number of channels the device has in a direction; 0 if it has none
UInt32 device_channels(AudioObjectID device, AudioDirection direction)
{
  AudioObjectPropertyAddress address{kAudioDevicePropertyStreamConfiguration,
    direction == AudioDirection::Capture ? kAudioDevicePropertyScopeInput :
    kAudioDevicePropertyScopeOutput, ELEMENT_MAIN};
  UInt32 size = 0;
  if (AudioObjectGetPropertyDataSize(device, &address, 0, nullptr, &size) != noErr || size == 0) {
    return 0;
  }
  std::vector<uint8_t> storage(size);
  auto * buffers = reinterpret_cast<AudioBufferList *>(storage.data());
  if (AudioObjectGetPropertyData(device, &address, 0, nullptr, &size, buffers) != noErr) {
    return 0;
  }
  UInt32 channels = 0;
  for (UInt32 i = 0; i < buffers->mNumberBuffers; i++) {
    channels += buffers->mBuffers[i].mNumberChannels;
  }
  return channels;
}

struct DeviceInfo
{
  AudioObjectID id;
  std::string uid;
  std::string name;
};

// Devices with streams for a direction
std::vector<DeviceInfo> list_devices(AudioDirection direction, OSStatus & status)
{
  std::vector<DeviceInfo> devices;
  AudioObjectPropertyAddress address{kAudioHardwarePropertyDevices,
    kAudioObjectPropertyScopeGlobal, ELEMENT_MAIN};
  UInt32 size = 0;
  status = AudioObjectGetPropertyDataSize(kAudioObjectSystemObject, &address, 0, nullptr, &size);
  if (status != noErr) {
    return devices;
  }
  std::vector<AudioObjectID> ids(size / sizeof(AudioObjectID));
  status = AudioObjectGetPropertyData(kAudioObjectSystemObject, &address, 0, nullptr, &size,
      ids.data());
  if (status != noErr) {
    return devices;
  }
  ids.resize(size / sizeof(AudioObjectID));
  for (AudioObjectID id : ids) {
    if (device_channels(id, direction) == 0) {
      continue;
    }
    devices.push_back({id, device_string_property(id, kAudioDevicePropertyDeviceUID),
        device_string_property(id, kAudioObjectPropertyName)});
  }
  return devices;
}

AudioObjectID default_device(AudioDirection direction)
{
  AudioObjectPropertyAddress address{
    direction == AudioDirection::Capture ? kAudioHardwarePropertyDefaultInputDevice :
    kAudioHardwarePropertyDefaultOutputDevice,
    kAudioObjectPropertyScopeGlobal, ELEMENT_MAIN};
  AudioObjectID device = kAudioObjectUnknown;
  UInt32 size = sizeof(device);
  if (AudioObjectGetPropertyData(kAudioObjectSystemObject, &address, 0, nullptr, &size,
      &device) != noErr)
  {
    return kAudioObjectUnknown;
  }
  return device;
}

bool make_stream_format(
  SampleFormat format, unsigned int channels, unsigned int samplerate,
  AudioStreamBasicDescription & asbd)
{
  auto sample_format = coreaudio_sample_format(format);
  if (!sample_format) {
    return false;
  }
  asbd = {};
  asbd.mSampleRate = samplerate;
  asbd.mFormatID = kAudioFormatLinearPCM;
  asbd.mFormatFlags = sample_format->is_float ? kAudioFormatFlagIsFloat :
    kAudioFormatFlagIsSignedInteger;
  // Without IsPacked (and IsAlignedHigh), the valid bits sit low in the container, as in ALSA
  if (sample_format->valid_bits == sample_format->container_bits) {
    asbd.mFormatFlags |= kAudioFormatFlagIsPacked;
  }
  asbd.mFramesPerPacket = 1;
  asbd.mChannelsPerFrame = channels;
  asbd.mBitsPerChannel = sample_format->valid_bits;
  asbd.mBytesPerFrame = channels * sample_format->container_bits / 8;
  asbd.mBytesPerPacket = asbd.mBytesPerFrame;
  return true;
}

// Fixed-size circular byte buffer
class ByteRing
{
public:
  void reset(size_t capacity)
  {
    data_.assign(capacity, 0);
    head_ = 0;
    size_ = 0;
  }
  void clear()
  {
    data_.clear();
    head_ = 0;
    size_ = 0;
  }
  size_t size() const {return size_;}
  size_t capacity() const {return data_.size();}
  size_t space() const {return data_.size() - size_;}

  // Append up to n bytes; returns the number appended
  size_t push(const uint8_t * src, size_t n)
  {
    n = std::min(n, space());
    size_t tail = (head_ + size_) % capacity();
    size_t first = std::min(n, capacity() - tail);
    std::memcpy(data_.data() + tail, src, first);
    std::memcpy(data_.data(), src + first, n - first);
    size_ += n;
    return n;
  }

  // Remove up to n bytes from the front, copying them to dst if not null; returns the count
  size_t pop(uint8_t * dst, size_t n)
  {
    n = std::min(n, size_);
    if (dst) {
      size_t first = std::min(n, capacity() - head_);
      std::memcpy(dst, data_.data() + head_, first);
      std::memcpy(dst + first, data_.data(), n - first);
    }
    head_ = capacity() ? (head_ + n) % capacity() : 0;
    size_ -= n;
    return n;
  }

private:
  std::vector<uint8_t> data_;
  size_t head_ = 0;
  size_t size_ = 0;
};

}  // namespace

std::optional<CoreAudioSampleFormat> coreaudio_sample_format(SampleFormat format)
{
  switch (format) {
    case SampleFormat::Float:
      return CoreAudioSampleFormat{true, 32, 32};
    case SampleFormat::Float64:
      return CoreAudioSampleFormat{true, 64, 64};
    case SampleFormat::S16:
      return CoreAudioSampleFormat{false, 16, 16};
    case SampleFormat::S32:
      return CoreAudioSampleFormat{false, 32, 32};
    case SampleFormat::S24:
      // S24 is 24 significant bits in a 32-bit container
      return CoreAudioSampleFormat{false, 32, 24};
    default:
      return std::nullopt;
  }
}

struct CoreAudioProxyImpl::Impl
{
  AudioQueueRef queue = nullptr;
  std::vector<AudioQueueBufferRef> buffers;
  AudioDirection direction = AudioDirection::Playback;
  std::string device_uid;          // empty for the system default device
  bool preopened = false;
  UInt32 bytes_per_frame = 0;
  UInt32 queue_buffer_bytes = 0;
  unsigned int samplerate = 0;

  // Shared with the audio queue's callback thread
  mutable std::mutex mutex;
  std::condition_variable cond;
  ByteRing ring;                   // playback: written, not yet queued; capture: not yet read
  size_t start_threshold = 0;      // playback starts once the ring holds this many bytes
  bool started = false;
  bool draining = false;           // playback: stop re-queuing buffers once the ring is empty
  bool stopping = false;           // the queue is being stopped; callbacks must not re-queue
  int in_flight = 0;               // playback buffers queued with Core Audio
  std::string error;

  // Fill a playback buffer from the ring. Returns false if it should not be queued (drained).
  // Called with the mutex held.
  bool fill_output(AudioQueueBufferRef buffer)
  {
    auto * dst = static_cast<uint8_t *>(buffer->mAudioData);
    size_t got = ring.pop(dst, queue_buffer_bytes);
    if (got == 0 && draining) {
      return false;
    }
    if (!draining && got < queue_buffer_bytes) {
      // Underrun: pad with silence (all-zero bytes in every sample format) to keep running
      std::memset(dst + got, 0, queue_buffer_bytes - got);
      got = queue_buffer_bytes;
    }
    buffer->mAudioDataByteSize = static_cast<UInt32>(got);
    return true;
  }

  static void output_callback(void * user, AudioQueueRef queue, AudioQueueBufferRef buffer)
  {
    auto * impl = static_cast<Impl *>(user);
    std::lock_guard<std::mutex> lock(impl->mutex);
    if (!impl->stopping && impl->fill_output(buffer)) {
      OSStatus status = AudioQueueEnqueueBuffer(queue, buffer, 0, nullptr);
      if (status == noErr) {
        impl->cond.notify_all();
        return;
      }
      if (impl->error.empty()) {
        impl->error = status_error("cannot queue playback buffer", status);
      }
    }
    impl->in_flight--;
    impl->cond.notify_all();
  }

  static void input_callback(
    void * user, AudioQueueRef queue, AudioQueueBufferRef buffer,
    const AudioTimeStamp *, UInt32, const AudioStreamPacketDescription *)
  {
    auto * impl = static_cast<Impl *>(user);
    std::lock_guard<std::mutex> lock(impl->mutex);
    if (impl->stopping) {
      return;
    }
    const auto * src = static_cast<const uint8_t *>(buffer->mAudioData);
    size_t bytes = buffer->mAudioDataByteSize;
    if (bytes > impl->ring.space()) {
      // read() has fallen behind: drop the oldest audio, whole frames only
      size_t excess = bytes - impl->ring.space();
      excess = (excess + impl->bytes_per_frame - 1) / impl->bytes_per_frame * impl->bytes_per_frame;
      impl->ring.pop(nullptr, excess);
    }
    impl->ring.push(src, bytes);
    impl->cond.notify_all();
    OSStatus status = AudioQueueEnqueueBuffer(queue, buffer, 0, nullptr);
    if (status != noErr && impl->error.empty()) {
      impl->error = status_error("cannot queue capture buffer", status);
    }
  }

  // Queue the playback buffers and start. Called without the mutex held.
  OSStatus start_playback()
  {
    for (AudioQueueBufferRef buffer : buffers) {
      {
        std::lock_guard<std::mutex> lock(mutex);
        if (!fill_output(buffer)) {
          break;
        }
        in_flight++;
      }
      OSStatus status = AudioQueueEnqueueBuffer(queue, buffer, 0, nullptr);
      if (status != noErr) {
        std::lock_guard<std::mutex> lock(mutex);
        in_flight--;
        return status;
      }
    }
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (in_flight == 0) {
        return noErr;  // Nothing to play
      }
      started = true;
    }
    OSStatus status = AudioQueueStart(queue, nullptr);
    if (status != noErr) {
      // The queued buffers will never play, so there is nothing to drain
      std::lock_guard<std::mutex> lock(mutex);
      started = false;
    }
    return status;
  }

  void dispose()
  {
    if (queue) {
      {
        std::lock_guard<std::mutex> lock(mutex);
        stopping = true;
      }
      AudioQueueStop(queue, true);
      // Disposing synchronously guarantees no callback runs after this
      AudioQueueDispose(queue, true);
      queue = nullptr;
    }
    buffers.clear();
    std::lock_guard<std::mutex> lock(mutex);
    ring.clear();
    started = false;
    draining = false;
    stopping = false;
    in_flight = 0;
    bytes_per_frame = 0;
    queue_buffer_bytes = 0;
  }
};

CoreAudioProxyImpl::CoreAudioProxyImpl()
: impl_(std::make_unique<Impl>()), format_(SampleFormat::Unknown)
{}

CoreAudioProxyImpl::~CoreAudioProxyImpl()
{
  close();
}

bool CoreAudioProxyImpl::is_open() const
{
  return impl_->queue != nullptr || impl_->preopened;
}

std::string CoreAudioProxyImpl::get_error() const
{
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->error;
}

int CoreAudioProxyImpl::fail(const std::string & message)
{
  {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->error = message;
  }
  RCLCPP_DEBUG(audio2_stream::logging::device(), "%s", message.c_str());
  return -1;
}

std::vector<std::string> CoreAudioProxyImpl::list_device_names(AudioDirection direction)
{
  OSStatus status = noErr;
  std::vector<std::string> names;
  for (const auto & device : list_devices(direction, status)) {
    names.push_back(device.name);
  }
  return names;
}

std::optional<std::string> CoreAudioProxyImpl::resolve_device(
  const std::string & device,
  AudioDirection direction)
{
  impl_->device_uid.clear();
  if (device.empty() || device == "default") {
    if (default_device(direction) == kAudioObjectUnknown) {
      return std::string("Core Audio: no default ") + direction_name(direction) + " device";
    }
    return std::nullopt;  // The audio queue uses the default device unless told otherwise
  }

  // Match an exact device UID, otherwise the first name containing the requested name
  OSStatus status = noErr;
  auto devices = list_devices(direction, status);
  if (status != noErr) {
    // Report the real cause rather than "not found" with an empty device list
    return status_error(std::string("cannot list ") + direction_name(direction) + " devices",
             status);
  }
  std::string wanted_lower = to_lower(device);
  const DeviceInfo * name_match = nullptr;
  for (const auto & info : devices) {
    if (info.uid == device) {
      impl_->device_uid = info.uid;
      return std::nullopt;
    }
    if (!name_match && to_lower(info.name).find(wanted_lower) != std::string::npos) {
      name_match = &info;
    }
  }
  if (name_match) {
    impl_->device_uid = name_match->uid;
    return std::nullopt;
  }
  std::string list;
  for (const auto & info : devices) {
    list += (list.empty() ? "'" : ", '") + info.name + "'";
  }
  return std::string("Core Audio: ") + direction_name(direction) + " device '" + device +
         "' not found. Available " + direction_name(direction) + " devices: " +
         (list.empty() ? "none" : list);
}

std::optional<std::string> CoreAudioProxyImpl::preopen(
  const std::string & device,
  AudioDirection direction)
{
  if (impl_->queue) {
    return std::nullopt;
  }
  device_name_ = device;
  impl_->direction = direction;
  auto resolve_error = resolve_device(device, direction);
  if (resolve_error) {
    fail(*resolve_error);
    return resolve_error;
  }
  impl_->preopened = true;
  return std::nullopt;
}

std::optional<std::string> CoreAudioProxyImpl::open(
  DeviceParams & params,
  AudioDirection direction)
{
  impl_->dispose();
  impl_->preopened = false;
  {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->error.clear();
  }
  if (params.channels == 0 || params.samplerate == 0) {
    std::string error = "Core Audio: invalid stream parameters: channels=" +
      std::to_string(params.channels) + ", samplerate=" + std::to_string(params.samplerate);
    fail(error);
    return error;
  }
  auto resolve_error = resolve_device(params.device, direction);
  if (resolve_error) {
    fail(*resolve_error);
    return resolve_error;
  }
  device_name_ = params.device;
  impl_->direction = direction;

  const unsigned long queue_buffer_frames =
    std::max(MIN_QUEUE_BUFFER_FRAMES, params.period_frames / 2);
  std::string error;

  // Sometimes a requested format fails but a different one succeeds (same order as ALSA)
  for (SampleFormat format : {params.format, SampleFormat::S32, SampleFormat::S16,
      SampleFormat::Float})
  {
    if (!error.empty()) {
      RCLCPP_DEBUG(audio2_stream::logging::device(),
        "Core Audio open failed (%s), retrying with format %d", error.c_str(),
        static_cast<int>(format));
    }
    AudioStreamBasicDescription asbd;
    if (!make_stream_format(format, params.channels, params.samplerate, asbd)) {
      error = "Core Audio: unsupported sample format " + std::to_string(static_cast<int>(format));
      continue;
    }
    OSStatus status;
    if (direction == AudioDirection::Playback) {
      status = AudioQueueNewOutput(&asbd, Impl::output_callback, impl_.get(), nullptr, nullptr, 0,
          &impl_->queue);
    } else {
      status = AudioQueueNewInput(&asbd, Impl::input_callback, impl_.get(), nullptr, nullptr, 0,
          &impl_->queue);
    }
    if (status != noErr) {
      impl_->queue = nullptr;
      error = status_error("cannot create audio queue", status);
      continue;
    }

    if (!impl_->device_uid.empty()) {
      CFStringRef uid = CFStringCreateWithCString(nullptr, impl_->device_uid.c_str(),
          kCFStringEncodingUTF8);
      status = AudioQueueSetProperty(impl_->queue, kAudioQueueProperty_CurrentDevice, &uid,
          sizeof(uid));
      CFRelease(uid);
      if (status != noErr) {
        // A device-level failure, so other formats will not help
        error = status_error("cannot select device '" + params.device + "'", status);
        break;
      }
    }

    impl_->bytes_per_frame = asbd.mBytesPerFrame;
    impl_->queue_buffer_bytes = static_cast<UInt32>(queue_buffer_frames * asbd.mBytesPerFrame);
    impl_->samplerate = params.samplerate;
    for (int i = 0; i < NUM_QUEUE_BUFFERS; i++) {
      AudioQueueBufferRef buffer = nullptr;
      status = AudioQueueAllocateBuffer(impl_->queue, impl_->queue_buffer_bytes, &buffer);
      if (status != noErr) {
        break;
      }
      impl_->buffers.push_back(buffer);
    }
    if (status != noErr) {
      error = status_error("cannot allocate audio queue buffers", status);
      break;
    }

    if (direction == AudioDirection::Playback) {
      std::lock_guard<std::mutex> lock(impl_->mutex);
      impl_->ring.reset(params.buffer_frames * asbd.mBytesPerFrame);
      // Start playback once half the buffer is filled, like ALSA's start threshold
      impl_->start_threshold = impl_->ring.capacity() / 2;
    } else {
      {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        impl_->ring.reset(static_cast<size_t>(std::max<unsigned long>(params.buffer_frames,
          static_cast<unsigned long>(params.samplerate) * CAPTURE_PENDING_SECONDS)) *
          asbd.mBytesPerFrame);
      }
      // Capture runs continuously; playback starts once data is buffered (see write())
      for (AudioQueueBufferRef buffer : impl_->buffers) {
        status = AudioQueueEnqueueBuffer(impl_->queue, buffer, 0, nullptr);
        if (status != noErr) {
          break;
        }
      }
      if (status == noErr) {
        status = AudioQueueStart(impl_->queue, nullptr);
      }
      if (status != noErr) {
        error = status_error("cannot start capture", status);
        break;
      }
      std::lock_guard<std::mutex> lock(impl_->mutex);
      impl_->started = true;
    }

    if (format != params.format) {
      RCLCPP_DEBUG(audio2_stream::logging::device(),
        "Requested sample format %d not available, using %d instead",
        static_cast<int>(params.format), static_cast<int>(format));
    }
    format_ = format;
    params.format = format;
    params.buffer_frames = static_cast<unsigned long>(
      (impl_->ring.capacity() + impl_->buffers.size() * impl_->queue_buffer_bytes) /
      asbd.mBytesPerFrame);
    RCLCPP_DEBUG(audio2_stream::logging::device(),
      "Opened Core Audio device %s for %s: buffer %lu frames", params.device.c_str(),
      direction_name(direction), params.buffer_frames);
    return std::nullopt;
  }

  impl_->dispose();
  if (error.empty()) {
    error = "Core Audio: cannot open audio device";
  }
  fail(error);
  return error;
}

void CoreAudioProxyImpl::close()
{
  if (!impl_->queue) {
    impl_->preopened = false;
    return;
  }
  if (impl_->direction == AudioDirection::Playback) {
    // Drain: let queued playback finish, like snd_pcm_drain
    bool start = false;
    size_t queued_bytes = 0;
    {
      std::lock_guard<std::mutex> lock(impl_->mutex);
      impl_->draining = true;
      // After a device error, queued audio cannot play; do not wait for it
      start = !impl_->started && impl_->ring.size() > 0 && impl_->error.empty();
      queued_bytes = impl_->ring.size() +
        static_cast<size_t>(impl_->in_flight) * impl_->queue_buffer_bytes;
    }
    if (start) {
      OSStatus status = impl_->start_playback();
      if (status != noErr) {
        fail(status_error("cannot start playback", status));
      }
      std::lock_guard<std::mutex> lock(impl_->mutex);
      queued_bytes = impl_->ring.size() + impl_->buffers.size() * impl_->queue_buffer_bytes;
    }
    int drain_ms = static_cast<int>(1000ULL * queued_bytes /
      std::max(impl_->bytes_per_frame * impl_->samplerate, 1u)) + DRAIN_MARGIN_MS;
    auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(drain_ms);
    bool started = false;
    {
      std::unique_lock<std::mutex> lock(impl_->mutex);
      impl_->cond.wait_until(lock, deadline,
        [this] {return !impl_->started || impl_->in_flight == 0;});
      started = impl_->started;
    }
    if (started) {
      // All buffers are back; stop once the device has played the last of them
      AudioQueueStop(impl_->queue, false);
      UInt32 running = 1;
      UInt32 size = sizeof(running);
      while (std::chrono::steady_clock::now() < deadline &&
        AudioQueueGetProperty(impl_->queue, kAudioQueueProperty_IsRunning, &running,
        &size) == noErr && running)
      {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
    }
  }
  impl_->dispose();
  impl_->preopened = false;
}

int CoreAudioProxyImpl::write(
  int samples,
  void * data,
  int channels,
  const std::atomic<bool> * shutdown_flag
)
{
  if (!impl_->queue || impl_->direction != AudioDirection::Playback) {
    return fail("Core Audio playback device is not opened");
  }
  if (channels <= 0) {
    return -2;
  } else if (samples <= 0) {
    return 0;
  }
  const size_t bytes_per_frame = impl_->bytes_per_frame;
  const size_t frames = static_cast<size_t>(samples / channels);
  const auto * src = static_cast<const uint8_t *>(data);
  size_t written = 0;  // bytes
  auto last_progress = std::chrono::steady_clock::now();

  while (written < frames * bytes_per_frame) {
    if (shutdown_flag && shutdown_flag->load()) {
      break;
    }
    bool start = false;
    {
      std::unique_lock<std::mutex> lock(impl_->mutex);
      if (!impl_->error.empty()) {
        return -1;
      }
      if (impl_->ring.space() < bytes_per_frame) {
        impl_->cond.wait_for(lock, WAIT_INTERVAL);
        if (impl_->ring.space() < bytes_per_frame) {
          if (std::chrono::steady_clock::now() - last_progress > STALL_TIMEOUT) {
            lock.unlock();
            return fail("Core Audio playback stalled; the device may have been removed");
          }
          continue;
        }
      }
      // Whole frames only, so a frame is never split between the ring's two ends
      size_t count = std::min(impl_->ring.space(), frames * bytes_per_frame - written);
      count -= count % bytes_per_frame;
      impl_->ring.push(src + written, count);
      written += count;
      last_progress = std::chrono::steady_clock::now();
      start = !impl_->started && impl_->ring.size() >= impl_->start_threshold;
    }
    if (start) {
      OSStatus status = impl_->start_playback();
      if (status != noErr) {
        return fail(status_error("cannot start playback", status));
      }
    }
  }
  return static_cast<int>(written / bytes_per_frame) * channels;
}

int CoreAudioProxyImpl::read(
  int samples,
  void * data,
  int channels,
  const std::atomic<bool> * shutdown_flag
)
{
  if (!impl_->queue || impl_->direction != AudioDirection::Capture) {
    return fail("Core Audio capture device is not opened");
  }
  if (channels <= 0) {
    return -2;
  } else if (samples <= 0) {
    return 0;
  }
  const size_t bytes_per_frame = impl_->bytes_per_frame;
  const size_t wanted = static_cast<size_t>(samples / channels) * bytes_per_frame;
  auto * dst = static_cast<uint8_t *>(data);
  size_t got = 0;  // bytes
  auto last_progress = std::chrono::steady_clock::now();

  while (got < wanted) {
    if (shutdown_flag && shutdown_flag->load()) {
      break;
    }
    std::unique_lock<std::mutex> lock(impl_->mutex);
    if (!impl_->error.empty()) {
      return -1;
    }
    if (impl_->ring.size() < bytes_per_frame) {
      impl_->cond.wait_for(lock, WAIT_INTERVAL);
      if (impl_->ring.size() < bytes_per_frame) {
        if (std::chrono::steady_clock::now() - last_progress > STALL_TIMEOUT) {
          lock.unlock();
          return fail("Core Audio capture stalled; the device may have been removed");
        }
        continue;
      }
    }
    size_t count = std::min(impl_->ring.size(), wanted - got);
    count -= count % bytes_per_frame;
    impl_->ring.pop(dst + got, count);
    got += count;
    last_progress = std::chrono::steady_clock::now();
  }
  return static_cast<int>(got / bytes_per_frame) * channels;
}
