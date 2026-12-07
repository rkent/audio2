#include "SpeechSegmenter.hpp"

#include <algorithm>

namespace audio2_whisper_stt
{

SpeechSegmenter::SpeechSegmenter(SegmenterSettings settings)
: settings_(settings)
{
}

void SpeechSegmenter::push(float probability, std::vector<SpeechSegment> & segments)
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

void SpeechSegmenter::finish(std::vector<SpeechSegment> & segments)
{
  if (in_speech_ && voiced_end_ - start_ >= settings_.min_speech) {
    segments.push_back(segment(voiced_end_, false));
  }
  in_speech_ = false;
}

int64_t SpeechSegmenter::keep_from() const
{
  return std::max<int64_t>(0, (in_speech_ ? start_ : position_) - settings_.pad);
}

SpeechSegment SpeechSegmenter::segment(int64_t end, bool partial) const
{
  SpeechSegment result;
  result.start = std::max<int64_t>(0, start_ - settings_.pad);
  result.end = std::min(position_, end + settings_.pad);
  result.partial = partial;
  return result;
}

}  // namespace audio2_whisper_stt
