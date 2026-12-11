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

// Tests of SpeechSegmenter, with made-up probabilities

#include <gtest/gtest.h>

#include <vector>

#include "audio2_stream/SpeechSegmenter.hpp"

using audio2_stream::SegmenterSettings;
using audio2_stream::SpeechSegment;
using audio2_stream::SpeechSegmenter;

namespace
{

// Windows of 100 samples, to keep the numbers simple
SegmenterSettings settings()
{
  SegmenterSettings s;
  s.window = 100;
  s.threshold = 0.5f;
  s.min_silence = 300;
  s.min_speech = 200;
  s.pad = 50;
  s.max_speech = 2000;
  s.partial_interval = 0;
  return s;
}

// Push count windows of probability; return the segments found
std::vector<SpeechSegment> push(SpeechSegmenter & segmenter, float probability, int count)
{
  std::vector<SpeechSegment> segments;
  for (int i = 0; i < count; ++i) {
    segmenter.push(probability, segments);
  }
  return segments;
}

}  // namespace

TEST(SpeechSegmenter, SpeechEndsAfterSilence)
{
  SpeechSegmenter segmenter(settings());
  EXPECT_TRUE(push(segmenter, 0.1f, 5).empty());
  EXPECT_EQ(segmenter.keep_from(), 450) << "only the padding before the present is kept";
  EXPECT_TRUE(push(segmenter, 0.9f, 4).empty());  // Speech: samples 500 to 900
  EXPECT_TRUE(segmenter.in_speech());
  EXPECT_EQ(segmenter.keep_from(), 450);
  EXPECT_TRUE(push(segmenter, 0.1f, 2).empty()) << "not enough silence yet";
  auto segments = push(segmenter, 0.1f, 1);
  ASSERT_EQ(segments.size(), 1u);
  EXPECT_EQ(segments[0].start, 450);
  EXPECT_EQ(segments[0].end, 950);
  EXPECT_FALSE(segments[0].partial);
  EXPECT_FALSE(segmenter.in_speech());
}

TEST(SpeechSegmenter, ShortSoundIgnored)
{
  SpeechSegmenter segmenter(settings());
  push(segmenter, 0.9f, 1);
  EXPECT_TRUE(push(segmenter, 0.1f, 5).empty()) << "100 samples is less than min_speech";
  EXPECT_FALSE(segmenter.in_speech());
}

TEST(SpeechSegmenter, Hysteresis)
{
  SpeechSegmenter segmenter(settings());
  push(segmenter, 0.9f, 2);
  // Below threshold, but above threshold - 0.15: still speech
  EXPECT_TRUE(push(segmenter, 0.4f, 5).empty());
  EXPECT_TRUE(segmenter.in_speech());
  auto segments = push(segmenter, 0.3f, 3);
  ASSERT_EQ(segments.size(), 1u);
  EXPECT_EQ(segments[0].start, 0) << "padding does not go before the stream";
  EXPECT_EQ(segments[0].end, 750);
}

TEST(SpeechSegmenter, LongSpeechIsCut)
{
  SpeechSegmenter segmenter(settings());
  auto segments = push(segmenter, 0.9f, 25);
  ASSERT_EQ(segments.size(), 1u);
  EXPECT_EQ(segments[0].start, 0);
  EXPECT_EQ(segments[0].end, 2000);
  EXPECT_TRUE(segmenter.in_speech()) << "the rest goes on as new speech";
  segments = push(segmenter, 0.1f, 3);
  ASSERT_EQ(segments.size(), 1u);
  EXPECT_EQ(segments[0].start, 1950);
  EXPECT_EQ(segments[0].end, 2550);
}

TEST(SpeechSegmenter, Partials)
{
  auto s = settings();
  s.partial_interval = 300;
  SpeechSegmenter segmenter(s);
  auto segments = push(segmenter, 0.9f, 7);
  ASSERT_EQ(segments.size(), 2u);
  EXPECT_TRUE(segments[0].partial);
  EXPECT_EQ(segments[0].end, 300);
  EXPECT_TRUE(segments[1].partial);
  EXPECT_EQ(segments[1].end, 600);
  segments = push(segmenter, 0.1f, 3);
  ASSERT_EQ(segments.size(), 1u);
  EXPECT_FALSE(segments[0].partial);
  EXPECT_EQ(segments[0].end, 750);
}

// Partials found together, as when transcribing has fallen behind: only the last is worth sending
TEST(SpeechSegmenter, DropsSupersededPartials)
{
  auto s = settings();
  s.partial_interval = 300;
  SpeechSegmenter segmenter(s);
  auto segments = push(segmenter, 0.9f, 10);
  ASSERT_EQ(segments.size(), 3u);
  drop_superseded_partials(segments);
  ASSERT_EQ(segments.size(), 1u);
  EXPECT_TRUE(segments[0].partial);
  EXPECT_EQ(segments[0].end, 900);

  // Partials and then the speech's end: only the final
  SpeechSegmenter ending(s);
  segments = push(ending, 0.9f, 7);
  auto more = push(ending, 0.1f, 3);
  segments.insert(segments.end(), more.begin(), more.end());
  ASSERT_EQ(segments.size(), 3u);
  drop_superseded_partials(segments);
  ASSERT_EQ(segments.size(), 1u);
  EXPECT_FALSE(segments[0].partial);
  EXPECT_EQ(segments[0].end, 750);

  // A final, then a partial of the next speech: both kept
  std::vector<SpeechSegment> two{{0, 500, false}, {600, 900, true}};
  drop_superseded_partials(two);
  EXPECT_EQ(two.size(), 2u);
}

TEST(SpeechSegmenter, FinishReportsSpeechGoingOn)
{
  SpeechSegmenter segmenter(settings());
  push(segmenter, 0.1f, 2);
  push(segmenter, 0.9f, 3);
  std::vector<SpeechSegment> segments;
  segmenter.finish(segments);
  ASSERT_EQ(segments.size(), 1u);
  EXPECT_EQ(segments[0].start, 150);
  EXPECT_EQ(segments[0].end, 500) << "padding only within the audio processed";

  segments.clear();
  segmenter.finish(segments);
  EXPECT_TRUE(segments.empty()) << "nothing more";
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
