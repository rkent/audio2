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

#ifndef AUDIO2_STREAM__SPEECHSEGMENTER_HPP_
#define AUDIO2_STREAM__SPEECHSEGMENTER_HPP_

// Finds speech in a stream from the probabilities a voice activity detector gives for each
// window of its audio, as the audio arrives. For speech-to-text engines that transcribe whole
// utterances. Header-only, so that engine plugins get it with audio2_stream::stt_engine.

#include <algorithm>
#include <cstdint>
#include <vector>

namespace audio2_stream
{

struct SegmenterSettings
{
  // Samples in each window that has a probability
  int64_t window = 512;
  // Speech starts at a window with at least this probability, and goes on until a run of
  // min_silence of windows below threshold - 0.15 (hysteresis, as Silero VAD does)
  float threshold = 0.5f;
  int64_t min_silence = 8000;
  // Speech shorter than this is ignored
  int64_t min_speech = 4000;
  // Audio kept before and after speech, so its first and last sounds are not cut off
  int64_t pad = 3200;
  // Longer speech is cut into pieces of at most this length
  int64_t max_speech = 400000;
  // While speech goes on, report it this often as a partial segment; 0 for never
  int64_t partial_interval = 0;
};

// Audio to transcribe: samples start to end (offsets from the start of the stream)
struct SpeechSegment
{
  int64_t start = 0;
  int64_t end = 0;
  // A partial segment: speech that is still going on
  bool partial = false;
};

class SpeechSegmenter
{
public:
  explicit SpeechSegmenter(SegmenterSettings settings)
  : settings_(settings) {}

  // The probability of speech in the next window. Appends any segments that are now known.
  void push(float probability, std::vector<SpeechSegment> & segments)
  {
    const int64_t window_start = position_;
    position_ += settings_.window;
    const float end_threshold = std::max(settings_.threshold - 0.15f, 0.01f);

    if (!in_speech_) {
      if (probability >= settings_.threshold) {
        in_speech_ = true;
        start_ = window_start;
        voiced_end_ = position_;
        last_report_ = window_start;
      }
      return;
    }

    const bool voiced = probability >= end_threshold;
    if (voiced) {
      voiced_end_ = position_;
    } else if (position_ - voiced_end_ >= settings_.min_silence) {
      // The speech has ended
      in_speech_ = false;
      if (voiced_end_ - start_ >= settings_.min_speech) {
        segments.push_back(segment(voiced_end_, false));
      }
      return;
    }

    if (position_ - start_ >= settings_.max_speech) {
      // Too long to wait for: transcribe it so far, and go on with the rest as new speech
      segments.push_back(segment(position_, false));
      start_ = position_;
      last_report_ = position_;
      return;
    }

    // A partial result only while speech is heard, not in a pause that may end it
    if (voiced && settings_.partial_interval > 0 &&
      position_ - last_report_ >= settings_.partial_interval &&
      voiced_end_ - start_ >= settings_.min_speech)
    {
      segments.push_back(segment(position_, true));
      last_report_ = position_;
    }
  }

  // The stream has ended: appends the speech going on, if any
  void finish(std::vector<SpeechSegment> & segments)
  {
    if (in_speech_ && voiced_end_ - start_ >= settings_.min_speech) {
      segments.push_back(segment(voiced_end_, false));
    }
    in_speech_ = false;
  }

  // The earliest sample a later segment can include; older audio can be discarded
  int64_t keep_from() const
  {
    return std::max<int64_t>(0, (in_speech_ ? start_ : position_) - settings_.pad);
  }
  // Samples processed so far
  int64_t position() const {return position_;}
  bool in_speech() const {return in_speech_;}

private:
  // A segment from start_ to end, padded, within the audio processed
  SpeechSegment segment(int64_t end, bool partial) const
  {
    SpeechSegment result;
    result.start = std::max<int64_t>(0, start_ - settings_.pad);
    result.end = std::min(position_, end + settings_.pad);
    result.partial = partial;
    return result;
  }

  SegmenterSettings settings_;
  int64_t position_ = 0;
  bool in_speech_ = false;
  // Where the current speech starts, and where its last window with speech ends
  int64_t start_ = 0;
  int64_t voiced_end_ = 0;
  // Where the last partial (or cut) segment ended
  int64_t last_report_ = 0;
};

// Drops each partial segment but the last: a later segment, partial or final, covers the same
// speech and more. Transcribing takes time, during which audio builds up, so segments found
// together are many when transcribing is slow: sending each partial would put transcribing
// further behind with every one, and the final result after them all.
inline void drop_superseded_partials(std::vector<SpeechSegment> & segments)
{
  if (segments.size() < 2) {
    return;
  }
  const auto last = segments.end() - 1;
  segments.erase(
    std::remove_if(segments.begin(), last,
    [](const SpeechSegment & segment) {return segment.partial;}),
    last);
}

}  // namespace audio2_stream

#endif  // AUDIO2_STREAM__SPEECHSEGMENTER_HPP_
