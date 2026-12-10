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

// Tests of EchoCanceller, with a simulated room: the microphone hears the reference through a
// short echo path, plus optionally a near-end talker (a tone)

#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <vector>

#include "audio2_stream/EchoCanceller.hpp"

using audio2_stream::EchoCanceller;

namespace
{

constexpr int RATE = 16000;
constexpr double PI = 3.14159265358979323846;

struct Room
{
  std::vector<float> reference;
  std::vector<float> echo;
  std::vector<float> near_end;
};

// seconds of white-noise reference, and its echo: 30 ms later at half amplitude, plus a weaker
// reflection at 45 ms
Room make_room(double seconds, float tone_amplitude)
{
  const std::size_t n = static_cast<std::size_t>(seconds * RATE);
  Room room;
  room.reference.resize(n);
  room.echo.assign(n, 0.0f);
  room.near_end.resize(n);
  std::mt19937 rng(42);
  std::uniform_real_distribution<float> noise(-0.3f, 0.3f);
  for (auto & v : room.reference) {
    v = noise(rng);
  }
  const std::size_t d1 = RATE * 30 / 1000;
  const std::size_t d2 = RATE * 45 / 1000;
  for (std::size_t i = 0; i < n; ++i) {
    if (i >= d1) {
      room.echo[i] += 0.5f * room.reference[i - d1];
    }
    if (i >= d2) {
      room.echo[i] += 0.2f * room.reference[i - d2];
    }
    room.near_end[i] = tone_amplitude * static_cast<float>(std::sin(2.0 * PI * 440.0 * i / RATE));
  }
  return room;
}

// Run mic = echo + near_end through a canceller in chunks of chunk frames
std::vector<float> run(EchoCanceller & canceller, const Room & room, std::size_t chunk)
{
  const std::size_t n = room.reference.size();
  std::vector<float> out(n);
  for (std::size_t i = 0; i < n; i += chunk) {
    const std::size_t frames = std::min(chunk, n - i);
    std::vector<float> mic(frames);
    for (std::size_t f = 0; f < frames; ++f) {
      mic[f] = room.echo[i + f] + room.near_end[i + f];
    }
    canceller.process(mic.data(), room.reference.data() + i, frames);
    std::copy(mic.begin(), mic.end(), out.begin() + i);
  }
  return out;
}

double energy(const std::vector<float> & v, std::size_t begin, std::size_t end)
{
  double sum = 0.0;
  for (std::size_t i = begin; i < end; ++i) {
    sum += static_cast<double>(v[i]) * v[i];
  }
  return sum;
}

// Amplitude of the 440 Hz component of v over [begin, end)
double tone_amplitude(const std::vector<float> & v, std::size_t begin, std::size_t end)
{
  double s = 0.0, c = 0.0;
  for (std::size_t i = begin; i < end; ++i) {
    s += v[i] * std::sin(2.0 * PI * 440.0 * i / RATE);
    c += v[i] * std::cos(2.0 * PI * 440.0 * i / RATE);
  }
  return 2.0 * std::hypot(s, c) / static_cast<double>(end - begin);
}

EchoCanceller::Options options()
{
  EchoCanceller::Options o;
  o.samplerate = RATE;
  o.channels = 1;
  o.tail_ms = 100;
  return o;
}

}  // namespace

TEST(EchoCanceller, OutputLagsByOneFrame)
{
  EchoCanceller canceller(options());
  EXPECT_EQ(canceller.frame_size(), static_cast<std::size_t>(RATE / 100));
  std::vector<float> mic(37, 0.5f);
  std::vector<float> ref(37, 0.0f);
  canceller.process(mic.data(), ref.data(), mic.size());
  for (float v : mic) {
    EXPECT_EQ(v, 0.0f);
  }
}

TEST(EchoCanceller, RemovesEcho)
{
  EchoCanceller canceller(options());
  const auto room = make_room(8.0, 0.0f);
  // Chunks that are not a whole number of processing frames
  const auto out = run(canceller, room, 137);
  // Compare the last 2 seconds, once the filter has converged
  const std::size_t begin = room.echo.size() - 2 * RATE;
  const std::size_t end = room.echo.size() - canceller.frame_size();
  const double before = energy(room.echo, begin, end);
  const double after = energy(out, begin + canceller.frame_size(), end + canceller.frame_size());
  const double erle_db = 10.0 * std::log10(before / std::max(after, 1e-12));
  RecordProperty("erle_db", std::to_string(erle_db));
  EXPECT_GT(erle_db, 15.0);
}

TEST(EchoCanceller, KeepsNearEndSpeech)
{
  EchoCanceller canceller(options());
  const auto room = make_room(8.0, 0.1f);
  const auto out = run(canceller, room, 160);
  const std::size_t lag = canceller.frame_size();
  const std::size_t begin = room.echo.size() - 2 * RATE;
  const std::size_t end = room.echo.size() - lag;
  // The tone comes through, delayed by one frame (a whole number of 440 Hz periods is not
  // needed: the amplitude measure ignores phase)
  std::vector<float> shifted(out.begin() + lag, out.end());
  const double kept = tone_amplitude(shifted, begin, end);
  EXPECT_GT(kept, 0.05);
  // ...while the echo is reduced: what is left besides the tone (whose phase the preprocessor
  // may shift) is much weaker than the echo
  const double tone_energy = kept * kept / 2.0 * static_cast<double>(end - begin);
  const double residual = energy(shifted, begin, end) - tone_energy;
  EXPECT_LT(residual, 0.2 * energy(room.echo, begin, end));
}

TEST(EchoCanceller, RejectsBadOptions)
{
  auto o = options();
  o.channels = 0;
  EXPECT_THROW(EchoCanceller canceller(o), std::invalid_argument);
}
