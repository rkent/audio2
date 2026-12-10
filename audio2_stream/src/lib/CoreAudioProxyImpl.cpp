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
#include <dispatch/dispatch.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <thread>

#include "audio2_stream/logging.hpp"
#include "boost/lockfree/spsc_queue.hpp"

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
// Wait for a callback this long before re-checking the shutdown flag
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

// The audio queue's callbacks run on its own thread, and read() and write() on the stream's. The
// two share only lock-free state: a single-producer, single-consumer byte queue, atomics, and a
// semaphore the callbacks signal, so neither side can block the other.
using ByteQueue = boost::lockfree::spsc_queue<uint8_t>;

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

  // Audio between this proxy and the audio queue. Playback: write() produces, and the output
  // callback consumes (start_playback() too, before the queue starts). Capture: the input
  // callback produces, and read() consumes. Made in open(), while no callback can run, and
  // freed in dispose(), after the last one.
  std::unique_ptr<ByteQueue> ring;
  size_t ring_capacity = 0;
  size_t start_threshold = 0;      // playback starts once the ring holds this many bytes

  // The stream's thread only
  bool started = false;
  std::string error;

  // Shared with the audio queue's callback thread
  std::atomic<bool> draining{false};  // playback: stop re-queuing buffers once the ring is empty
  std::atomic<bool> stopping{false};  // the queue is being stopped; callbacks must not re-queue
  std::atomic<int> in_flight{0};      // playback buffers queued with Core Audio
  std::atomic<bool> overrun{false};   // capture: the ring was full, so captured audio was dropped
  // The first failure in a callback, which only records it
  std::atomic<OSStatus> callback_status{noErr};
  // Signalled by the callbacks when they make room or add audio. Signals that come while no one
  // waits make that many later waits return at once; every waiter checks again, so that costs
  // only a pass of its loop. dispatch_semaphore_signal() takes no lock.
  dispatch_semaphore_t progress;

  Impl()
  : progress(dispatch_semaphore_create(0))
  {}

  ~Impl()
  {
    dispose();
    dispatch_release(progress);
  }

  Impl(const Impl &) = delete;
  Impl & operator=(const Impl &) = delete;

  // Wait for a callback's signal, at most timeout
  void wait(std::chrono::nanoseconds timeout)
  {
    dispatch_semaphore_wait(progress, dispatch_time(DISPATCH_TIME_NOW, timeout.count()));
  }

  // Playback bytes in the ring. On the stream's thread, the ring's producer.
  size_t queued_bytes() const
  {
    return ring ? ring_capacity - ring->write_available() : 0;
  }

  void record_callback_failure(OSStatus status)
  {
    OSStatus expected = noErr;
    callback_status.compare_exchange_strong(expected, status);
  }

  std::string callback_error() const
  {
    const OSStatus status = callback_status.load();
    if (status == noErr) {
      return std::string();
    }
    return status_error(direction == AudioDirection::Playback ?
             "cannot queue playback buffer" : "cannot queue capture buffer", status);
  }

  bool failed() const
  {
    return !error.empty() || callback_status.load() != noErr;
  }

  // Fill a playback buffer from the ring. Returns false if it should not be queued (drained).
  bool fill_output(AudioQueueBufferRef buffer)
  {
    auto * dst = static_cast<uint8_t *>(buffer->mAudioData);
    size_t got = ring->pop(dst, queue_buffer_bytes);
    const bool drain = draining.load();
    if (got == 0 && drain) {
      return false;
    }
    if (!drain && got < queue_buffer_bytes) {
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
    if (!impl->stopping.load() && impl->fill_output(buffer)) {
      OSStatus status = AudioQueueEnqueueBuffer(queue, buffer, 0, nullptr);
      if (status == noErr) {
        dispatch_semaphore_signal(impl->progress);
        return;
      }
      impl->record_callback_failure(status);
    }
    impl->in_flight.fetch_sub(1);
    dispatch_semaphore_signal(impl->progress);
  }

  static void input_callback(
    void * user, AudioQueueRef queue, AudioQueueBufferRef buffer,
    const AudioTimeStamp *, UInt32, const AudioStreamPacketDescription *)
  {
    auto * impl = static_cast<Impl *>(user);
    if (impl->stopping.load()) {
      return;
    }
    const auto * src = static_cast<const uint8_t *>(buffer->mAudioData);
    const size_t bytes = buffer->mAudioDataByteSize;
    if (bytes > impl->ring->write_available()) {
      // read() has fallen behind. Only read() may remove audio, so drop this buffer and have
      // read() drop what it has not read.
      impl->overrun.store(true);
    } else {
      impl->ring->push(src, bytes);
    }
    dispatch_semaphore_signal(impl->progress);
    OSStatus status = AudioQueueEnqueueBuffer(queue, buffer, 0, nullptr);
    if (status != noErr) {
      impl->record_callback_failure(status);
    }
  }

  // Queue the playback buffers and start. Until the queue starts no callback runs, so this
  // thread may consume from the ring.
  OSStatus start_playback()
  {
    for (AudioQueueBufferRef buffer : buffers) {
      if (!fill_output(buffer)) {
        break;
      }
      in_flight.fetch_add(1);
      OSStatus status = AudioQueueEnqueueBuffer(queue, buffer, 0, nullptr);
      if (status != noErr) {
        in_flight.fetch_sub(1);
        return status;
      }
    }
    if (in_flight.load() == 0) {
      return noErr;  // Nothing to play
    }
    started = true;
    OSStatus status = AudioQueueStart(queue, nullptr);
    if (status != noErr) {
      // The queued buffers will never play, so there is nothing to drain
      started = false;
    }
    return status;
  }

  void dispose()
  {
    if (queue) {
      stopping.store(true);
      AudioQueueStop(queue, true);
      // Disposing synchronously guarantees no callback runs after this
      AudioQueueDispose(queue, true);
      queue = nullptr;
    }
    buffers.clear();
    ring.reset();
    ring_capacity = 0;
    started = false;
    draining.store(false);
    stopping.store(false);
    in_flight.store(0);
    overrun.store(false);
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
  return impl_->error.empty() ? impl_->callback_error() : impl_->error;
}

int CoreAudioProxyImpl::fail(const std::string & message)
{
  impl_->error = message;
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
  // No callback runs once disposed
  impl_->error.clear();
  impl_->callback_status.store(noErr);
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
      impl_->ring_capacity = params.buffer_frames * asbd.mBytesPerFrame;
      impl_->ring = std::make_unique<ByteQueue>(impl_->ring_capacity);
      // Start playback once half the buffer is filled, like ALSA's start threshold
      impl_->start_threshold = impl_->ring_capacity / 2;
    } else {
      impl_->ring_capacity = static_cast<size_t>(std::max<unsigned long>(params.buffer_frames,
        static_cast<unsigned long>(params.samplerate) * CAPTURE_PENDING_SECONDS)) *
        asbd.mBytesPerFrame;
      impl_->ring = std::make_unique<ByteQueue>(impl_->ring_capacity);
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
      (impl_->ring_capacity + impl_->buffers.size() * impl_->queue_buffer_bytes) /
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
    impl_->draining.store(true);
    // After a device error, queued audio cannot play; do not wait for it
    const bool start = !impl_->started && impl_->queued_bytes() > 0 && !impl_->failed();
    size_t queued_bytes = impl_->queued_bytes() +
      static_cast<size_t>(impl_->in_flight.load()) * impl_->queue_buffer_bytes;
    if (start) {
      OSStatus status = impl_->start_playback();
      if (status != noErr) {
        fail(status_error("cannot start playback", status));
      }
      queued_bytes = impl_->queued_bytes() + impl_->buffers.size() * impl_->queue_buffer_bytes;
    }
    int drain_ms = static_cast<int>(1000ULL * queued_bytes /
      std::max(impl_->bytes_per_frame * impl_->samplerate, 1u)) + DRAIN_MARGIN_MS;
    auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(drain_ms);
    // Each callback that does not re-queue its buffer signals
    while (impl_->started && impl_->in_flight.load() > 0) {
      const auto now = std::chrono::steady_clock::now();
      if (now >= deadline) {
        break;
      }
      impl_->wait(std::min<std::chrono::nanoseconds>(deadline - now, WAIT_INTERVAL));
    }
    if (impl_->started) {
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
    if (impl_->failed()) {
      return -1;
    }
    // Whole frames only, so the ring always holds whole frames
    size_t space = impl_->ring->write_available();
    space -= space % bytes_per_frame;
    if (space == 0) {
      impl_->wait(WAIT_INTERVAL);
      if (std::chrono::steady_clock::now() - last_progress > STALL_TIMEOUT) {
        return fail("Core Audio playback stalled; the device may have been removed");
      }
      continue;
    }
    const size_t count = std::min(space, frames * bytes_per_frame - written);
    impl_->ring->push(src + written, count);
    written += count;
    last_progress = std::chrono::steady_clock::now();
    if (!impl_->started && impl_->queued_bytes() >= impl_->start_threshold) {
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

  if (impl_->overrun.exchange(false)) {
    // Reading fell so far behind that captured audio was dropped: skip what is waiting too,
    // and carry on from the newest audio
    const size_t dropped = impl_->ring->consume_all([](uint8_t) {});
    RCLCPP_DEBUG(audio2_stream::logging::device(),
      "Core Audio capture fell behind; dropped %zu frames", dropped / bytes_per_frame);
  }
  while (got < wanted) {
    if (shutdown_flag && shutdown_flag->load()) {
      break;
    }
    if (impl_->failed()) {
      return -1;
    }
    // The input callback adds whole frames
    const size_t available = impl_->ring->read_available();
    if (available < bytes_per_frame) {
      impl_->wait(WAIT_INTERVAL);
      if (std::chrono::steady_clock::now() - last_progress > STALL_TIMEOUT) {
        return fail("Core Audio capture stalled; the device may have been removed");
      }
      continue;
    }
    size_t count = std::min(available, wanted - got);
    count -= count % bytes_per_frame;
    impl_->ring->pop(dst + got, count);
    got += count;
    last_progress = std::chrono::steady_clock::now();
  }
  return static_cast<int>(got / bytes_per_frame) * channels;
}
