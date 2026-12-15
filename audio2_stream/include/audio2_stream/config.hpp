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

#ifndef AUDIO2_STREAM__CONFIG_HPP_
#define AUDIO2_STREAM__CONFIG_HPP_

#include "audio2_stream/sample_format.hpp"
#include <sndfile.hh>

// These are set in order of preference so sorting gives the lowest as preferable.
typedef enum
{
  SFG_FLOAT,
  SFG_SHORT,
  SFG_INT,
  SFG_BYTE,
  SFG_DOUBLE,
  SFG_NONE,
  SFG_INVALID
} SfgRwFormat;

// Default read/write format for audio streams
const SfgRwFormat SFG_RW_FORMAT = SFG_FLOAT;

// Preferred rate if multiple compatible rates are found between source and sink
const int PREFERRED_RATE = 24000;
// Extra buffer size (in bytes) to allocate for sound file wrapper headers, plus
// HEADER_BYTES_PER_CHANNEL for each channel. libsndfile's float WAV header is 72 + 8 * channels.
const int MAX_HEADER = 128;
const int HEADER_BYTES_PER_CHANNEL = 8;

// Number of frames per audio queue chunk
const int STREAM_QUEUE_FRAMES = 480;

// Audio device configuration defaults (all backends)
const int DEVICE_PERIOD_SIZE = 1024;
const int DEVICE_BUFFER_PERIODS = 4;
const long unsigned int DEVICE_BUFFER_SIZE = DEVICE_PERIOD_SIZE * DEVICE_BUFFER_PERIODS;
// TODO(rkent): this is locking out pipewire, and vice versa when pipewire is active.
//   The issue is that in Docker, I am not connecting to pipewire, but
//   to a dmixer device. Apparently I can't do that.
// "default" selects the system default device (ALSA) or default endpoint (WASAPI)
#define DEFAULT_DEVICE_NAME "default"
const SampleFormat DEFAULT_SAMPLE_FORMAT = SampleFormat::Float;
const int DEFAULT_CHANNELS = 2;
const int DEFAULT_SAMPLERATE = 48000;

// Size of audio queue for buffering between source and sink
const int AUDIO_QUEUE_SIZE = 100;

// A looping file's end is crossfaded into its start over this many milliseconds (at most half
// the file), so the seam has no step in the waveform, which is heard as a click
const int LOOP_CROSSFADE_MS = 50;
// A source that falls further than this many milliseconds behind its schedule (for example while
// generating audio) restarts the schedule from now; less lateness is caught up
const int SOURCE_RESCHEDULE_MS = 50;
// A device sink fades a stream out over this many milliseconds when it ends or is stopped,
// rather than stepping to silence
const int FADE_OUT_MS = 10;

// Default depth of the QoS of audio chunk topics (the chunk_qos_depth parameter)
const int AUDIO_CHUNK_QOS = 100;

#endif  // AUDIO2_STREAM__CONFIG_HPP_
