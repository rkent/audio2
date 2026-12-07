#ifndef AUDIO2_WHISPER_STT__SPEECHSEGMENTER_HPP_
#define AUDIO2_WHISPER_STT__SPEECHSEGMENTER_HPP_

// Finds speech in a stream from the probabilities a voice activity detector gives for each
// window of its audio, as the audio arrives. Internal to audio2_whisper_stt; not installed.

#include <cstdint>
#include <vector>

namespace audio2_whisper_stt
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
  explicit SpeechSegmenter(SegmenterSettings settings);

  // The probability of speech in the next window. Appends any segments that are now known.
  void push(float probability, std::vector<SpeechSegment> & segments);
  // The stream has ended: appends the speech going on, if any
  void finish(std::vector<SpeechSegment> & segments);

  // The earliest sample a later segment can include; older audio can be discarded
  int64_t keep_from() const;
  // Samples processed so far
  int64_t position() const {return position_;}
  bool in_speech() const {return in_speech_;}

private:
  // A segment from start_ to end, padded, within the audio processed
  SpeechSegment segment(int64_t end, bool partial) const;

  SegmenterSettings settings_;
  int64_t position_ = 0;
  bool in_speech_ = false;
  // Where the current speech starts, and where its last window with speech ends
  int64_t start_ = 0;
  int64_t voiced_end_ = 0;
  // Where the last partial (or cut) segment ended
  int64_t last_report_ = 0;
};

}  // namespace audio2_whisper_stt

#endif  // AUDIO2_WHISPER_STT__SPEECHSEGMENTER_HPP_
