// Copyright (c) 2025 R. Kent James <kent@caspia.com>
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

#include "audio2_stream/buffer_file.hpp"

#include <algorithm>
#include <limits>
#include <cstring>
#include <ios>
#include <fstream>
#include <cstdio>

#include <sndfile.hh>
#include "rclcpp/rclcpp.hpp"
#include "audio2_stream/logging.hpp"

// Virtual I/O callbacks
static sf_count_t vio_get_filelen(void *user_data)
{
  VIO_DATA *vio = static_cast<VIO_DATA *>(user_data);
  return vio->length;
}

static sf_count_t vio_seek(sf_count_t offset, int whence, void *user_data)
{
  VIO_DATA *vio = static_cast<VIO_DATA *>(user_data);
  switch (whence) {
    case SEEK_SET:
      vio->offset = offset;
      break;
    case SEEK_CUR:
      vio->offset += offset;
      break;
    case SEEK_END:
      vio->offset = vio->length + offset;
      break;
    default:
      return -1;
  }
  if (vio->offset < 0) {vio->offset = 0;}
  if (vio->offset > vio->length) {vio->offset = vio->length;}
  return vio->offset;
}

static sf_count_t vio_read(void *ptr, sf_count_t count, void *user_data)
{
  VIO_DATA *vio = static_cast<VIO_DATA *>(user_data);
  sf_count_t available = vio->length - vio->offset;
  sf_count_t to_read = (count < available) ? count : available;
  memcpy(ptr, vio->data + vio->offset, to_read);
  vio->offset += to_read;
  return to_read;
}

static sf_count_t vio_write(const void *ptr, sf_count_t count, void *user_data)
{
  VIO_DATA *vio = static_cast<VIO_DATA *>(user_data);
  sf_count_t available = vio->capacity - vio->offset;
  sf_count_t to_write = (count < available) ? count : available;

  if (to_write > 0) {
    memcpy(vio->data + vio->offset, ptr, to_write);
    vio->offset += to_write;
        // Update length if we've written past the current end
    if (vio->offset > vio->length) {
      vio->length = vio->offset;
    }
  }
  return to_write;
}

static sf_count_t vio_tell(void *user_data)
{
  VIO_DATA *vio = static_cast<VIO_DATA *>(user_data);
  return vio->offset;
}

static SF_VIRTUAL_IO vio = {
  vio_get_filelen,
  vio_seek,
  vio_read,
  vio_write,
  vio_tell
};

// Convert sndfile format to human-readable string.
std::string format_to_string(int format)
{
  SF_FORMAT_INFO major_info, subtype_info;
  subtype_info.format = format & SF_FORMAT_SUBMASK;
  major_info.format = format;

    // Get major format info
  if (sf_command (nullptr, SFC_GET_FORMAT_INFO, &major_info, sizeof(major_info))) {
    major_info.name = "Unknown";
  }
    // Get subtype format info
  if (sf_command (nullptr, SFC_GET_FORMAT_INFO, &subtype_info, sizeof(subtype_info))) {
    subtype_info.name = "Unknown";
  }
  if (std::strcmp(major_info.name, subtype_info.name) != 0) {
    return std::string(major_info.name) + '(' + std::string(subtype_info.name) + ')';
  }
  return std::string(major_info.name);
}

std::optional<std::string> open_sndfile_from_buffer(
  VIO_SOUNDFILE_HANDLE & vio_sndfileh, int mode,
  int format, int channels, int samplerate)
{
  vio_sndfileh.fileh = SndfileHandle(vio, &vio_sndfileh.vio_data, mode, format, channels,
    samplerate);
  if (vio_sndfileh.fileh.error()) {
    return vio_sndfileh.fileh.strError();
  }
  return std::nullopt;
}

// Open a virtual sound file for reading from a vector buffer.
std::optional<std::string> ropen_vio_from_vector(
  const std::vector<unsigned char> & vector,
  VIO_SOUNDFILE_HANDLE & vio_sndfileh
)
{
    // TODO(rkent): Standardize types to avoid monstrosities like this
  vio_sndfileh.vio_data.data = const_cast<char *>(reinterpret_cast<const char *>(vector.data()));
  vio_sndfileh.vio_data.length = static_cast<sf_count_t>(vector.size());
  vio_sndfileh.vio_data.offset = 0;
  vio_sndfileh.vio_data.capacity = static_cast<sf_count_t>(vector.capacity());
  vio_sndfileh.fileh = SndfileHandle(
        vio,
        &vio_sndfileh.vio_data,
        SFM_READ
  );
  if (vio_sndfileh.fileh.error()) {
    return std::string("Failed to open buffer as sound file: ") + vio_sndfileh.fileh.strError();
  }
  return std::nullopt;
}

std::optional<std::string> wopen_vio_to_vector(
  std::vector<unsigned char> & vector,
  VIO_SOUNDFILE_HANDLE & vio_sndfileh,
  SfgRwFormat sfg_format,
  int sf_format,
  int channels,
  int samplerate,
  int frames
)
{
  // Size for the wider of the samples written and the samples stored in the file, which can be
  // wider (e.g. float written to a double file). vio_write cannot grow the buffer.
  int sample_size = std::max(sample_size_from_sfg_format(sfg_format),
      sample_size_from_sfg_format(sfg_format_from_sndfile_format(sf_format)));
  auto bytes_per_chunk = frames * channels * sample_size;
  // Headers grow with the channel count: a float WAV file's PEAK chunk has 8 bytes per channel
  size_t file_size = bytes_per_chunk + MAX_HEADER + HEADER_BYTES_PER_CHANNEL * channels;
  // libsndfile writes through vio_data.data, so the bytes must be elements of the vector, not
  // just reserved capacity. The encoded length is tracked in vio_data.length.
  vector.assign(file_size, 0);

  vio_sndfileh.vio_data.data = reinterpret_cast<char *>(vector.data());
  vio_sndfileh.vio_data.length = 0;
  vio_sndfileh.vio_data.offset = 0;
  vio_sndfileh.vio_data.capacity = static_cast<sf_count_t>(vector.size());
  vio_sndfileh.fileh = SndfileHandle(
        vio,
        &vio_sndfileh.vio_data,
        SFM_WRITE,
        sf_format,
        channels,
        samplerate
  );
  if (vio_sndfileh.fileh.error()) {
    return std::string("Failed to open buffer as sound file for writing: ") +
           vio_sndfileh.fileh.strError();
  }
  return std::nullopt;
}

// Write samples from a buffer to a SNDFILE with scaling and conversion.
int sfg_write_convert(
  SndfileHandle & fileh, SfgRwFormat from_format, SfgRwFormat to_format,
  char * buffer, int samples)
{
  if (samples <= 0) {
    return samples;
  }
  int total = 0;
  const int CONVERT_BUFF_SIZE = 8192;
  char byte_buffer[CONVERT_BUFF_SIZE];
  int convert_samples = std::min(samples,
    CONVERT_BUFF_SIZE / sample_size_from_sfg_format(to_format));
  int offset = 0;
  while (samples > 0) {
    int to_process = std::min(samples, convert_samples);
        // Convert to target format in byte_buffer
    int samples_converted = convert_types(from_format, to_format, buffer + offset, byte_buffer,
      to_process);
    if (samples_converted < 0) {
      RCLCPP_ERROR(audio2_stream::logging::file(), "Error converting sample types: %d",
        samples_converted);
      return samples_converted;       // Conversion error
    }
        // Write converted samples to sndfile
    int written = sfg_write(fileh.rawHandle(), to_format, byte_buffer, samples_converted);
    if (written < 0) {
      RCLCPP_ERROR(audio2_stream::logging::file(), "Error writing to sound file: %d", written);
      return written;       // Write error
    }
    samples -= samples_converted;
    offset += samples_converted * sample_size_from_sfg_format(from_format);
    total += written;
  }
  return total;
}
int sfg_write(SNDFILE * sndfile, SfgRwFormat format, void * buffer, int samples)
{
  switch (format) {
    case SFG_SHORT:
      return sf_write_short(sndfile, reinterpret_cast<short *>(buffer), samples);
    case SFG_INT:
      return sf_write_int(sndfile, reinterpret_cast<int *>(buffer), samples);
    case SFG_FLOAT:
      return sf_write_float(sndfile, reinterpret_cast<float *>(buffer), samples);
    case SFG_DOUBLE:
      return sf_write_double(sndfile, reinterpret_cast<double *>(buffer), samples);
    default:
      return -1;       // Unsupported format
  }
  return -2;   // Should not reach here
}

// Get sample size from our SfgRwFormat enum
int sample_size_from_sfg_format(SfgRwFormat format)
{
  switch (format) {
    case SFG_BYTE:
      return 1;
    case SFG_SHORT:
      return 2;
    case SFG_INT:
      return 4;
    case SFG_FLOAT:
      return 4;
    case SFG_DOUBLE:
      return 8;
    default:
      return -1;       // Unsupported format
  }
}

// String representation of SfgRwFormat
const char * sfg_format_to_string(SfgRwFormat format)
{
  switch (format) {
    case SFG_BYTE:
      return "BYTE";
    case SFG_SHORT:
      return "SHORT";
    case SFG_INT:
      return "INT";
    case SFG_FLOAT:
      return "FLOAT";
    case SFG_DOUBLE:
      return "DOUBLE";
    default:
      return "UNKNOWN";
  }
}

// Read/write type to use for different sndfile formats
SfgRwFormat sfg_format_from_sndfile_format(int sf_format)
{
  int sub_format = sf_format & SF_FORMAT_SUBMASK;

  switch (sub_format) {
    case SF_FORMAT_PCM_U8:
    case SF_FORMAT_PCM_S8:
      return SFG_BYTE;
    case SF_FORMAT_PCM_16:
    case SNDFILE_FORMAT_MPEG_LAYER_III:
    case SF_FORMAT_ALAC_16:
      return SFG_SHORT;
    case SF_FORMAT_PCM_24:
    case SF_FORMAT_PCM_32:
    case SF_FORMAT_VORBIS:
    case SF_FORMAT_OPUS:
    case SF_FORMAT_ALAC_20:
    case SF_FORMAT_ALAC_24:
    case SF_FORMAT_ALAC_32:
      return SFG_INT;
    case SF_FORMAT_FLOAT:
      return SFG_FLOAT;
    case SF_FORMAT_DOUBLE:
      return SFG_DOUBLE;
    default:
      RCLCPP_WARN(audio2_stream::logging::file(), "Unsupported sound file sub-format 0x%x",
        sub_format);
      return SFG_INT;       // Default to INT for unsupported formats
  }
}

int sfg_read(SndfileHandle & sndfileh, SfgRwFormat format, void * buffer, int samples)
{
  if (samples <= 0) {
    return 0;
  }
  switch (format) {
    case SFG_SHORT:
      return sndfileh.read(reinterpret_cast<short *>(buffer), samples);
    case SFG_INT:
      return sndfileh.read(reinterpret_cast<int *>(buffer), samples);
    case SFG_FLOAT:
      return sndfileh.read(reinterpret_cast<float *>(buffer), samples);
    case SFG_DOUBLE:
      return sndfileh.read(reinterpret_cast<double *>(buffer), samples);
    default:
      return -1;       // Unsupported format
  }
  return -2;   // Should not reach here
}

// Scale factors for converting float to integer formats
float SCALE_S8 = 1LL << 7;
float SCALE_S16 = 1LL << 15;
float SCALE_S20 = 1LL << 19;
float SCALE_S24 = 1LL << 23;
float SCALE_S32 = 1LL << 31;

int
scale_data(
  int readcount, SampleFormat read_format, SampleFormat alsa_format,
  void * r_buffer, void * w_buffer, float scale)
{
    // TODO(rkent): return r_buffer directly if same data type
  for (int i = 0; i < readcount; ++i) {
    if (read_format == SampleFormat::S32) {
      if (alsa_format == SampleFormat::S32) {
        (reinterpret_cast<int *>(w_buffer))[i] = (reinterpret_cast<int *>(r_buffer))[i];
        continue;
      } else if (alsa_format == SampleFormat::S16) {
        (reinterpret_cast<short *>(w_buffer))[i] =
          static_cast<short>((reinterpret_cast<int *>(r_buffer))[i]);
        continue;
      }
      float value = (reinterpret_cast<int *>(r_buffer))[i] / scale;
      if (alsa_format == SampleFormat::Float) {
        (reinterpret_cast<float *>(w_buffer))[i] = value;
      } else if (alsa_format == SampleFormat::Float64) {
        (reinterpret_cast<double *>(w_buffer))[i] = static_cast<double>(value);
      } else {
        return -1;         // Unsupported ALSA format for int playback
      }
    } else if (read_format == SampleFormat::S16) {
      if (alsa_format == SampleFormat::S16) {
        (reinterpret_cast<short *>(w_buffer))[i] = (reinterpret_cast<short *>(r_buffer))[i];
        continue;
      } else if (alsa_format == SampleFormat::S32) {
        (reinterpret_cast<int *>(w_buffer))[i] =
          static_cast<int>((reinterpret_cast<short *>(r_buffer))[i]);
        continue;
      }
      float value = static_cast<float>((reinterpret_cast<short *>(r_buffer))[i]) / scale;
            // printf("Scaled S16 value: %f\n", value) ;
      if (alsa_format == SampleFormat::Float) {
        (reinterpret_cast<float *>(w_buffer))[i] = value;
        continue;
      } else if (alsa_format == SampleFormat::Float64) {
        (reinterpret_cast<double *>(w_buffer))[i] = static_cast<double>(value);
        continue;
      } else {
        return -2;         // Unsupported ALSA format for short playback
      }
    } else if (read_format == SampleFormat::Float) {
      if (alsa_format == SampleFormat::Float) {
        (reinterpret_cast<float *>(w_buffer))[i] = (reinterpret_cast<float *>(r_buffer))[i];
        continue;
      } else if (alsa_format == SampleFormat::Float64) {
        (reinterpret_cast<double *>(w_buffer))[i] =
          static_cast<double>((reinterpret_cast<float *>(r_buffer))[i]);
        continue;
      }
      float value = (reinterpret_cast<float *>((r_buffer))[i]) * scale;
      if (alsa_format == SampleFormat::S16) {
        (reinterpret_cast<short *>(w_buffer))[i] = static_cast<short>(value);
      } else if (alsa_format == SampleFormat::S32) {
        (reinterpret_cast<int *>(w_buffer))[i] = static_cast<int>(value);
      } else {
        return -3;         // Unsupported ALSA format for float playback
      }
    } else if (read_format == SampleFormat::Float64) {
      if (alsa_format == SampleFormat::Float64) {
        (reinterpret_cast<double *>(w_buffer))[i] = (reinterpret_cast<double *>(r_buffer))[i];
        continue;
      } else if (alsa_format == SampleFormat::Float) {
        (reinterpret_cast<float *>(w_buffer))[i] =
          static_cast<float>((reinterpret_cast<double *>(r_buffer))[i]);
        continue;
      }
      double value = (reinterpret_cast<double *>(r_buffer))[i] * static_cast<double>(scale);
      if (alsa_format == SampleFormat::S16) {
        (reinterpret_cast<short *>(w_buffer))[i] = static_cast<short>(value);
        continue;
      } else if (alsa_format == SampleFormat::S32) {
        (reinterpret_cast<int *>(w_buffer))[i] = static_cast<int>(value);
        continue;
      } else {
        return -4;         // Unsupported ALSA format for double playback
      }
    } else {
      return -5;       // Unsupported read type for scaling
    }
  }
  return 0;
}

std::optional<std::string> create_convert_vectors(
  SfgRwFormat r_format, SfgRwFormat w_format, int samples,
  std::vector<uint8_t> & r_buffer, std::vector<uint8_t> & w_buffer)
{
  if (r_format == SFG_NONE || r_format == SFG_INVALID) {
    return "Invalid read format for convert vectors";
  }
  if (w_format == SFG_NONE || w_format == SFG_INVALID) {
    return "Invalid write format for convert vectors";
  }
  auto r_sample_size = sample_size_from_sfg_format(r_format);
  auto w_sample_size = sample_size_from_sfg_format(w_format);
  auto r_buffer_size = samples * r_sample_size;
  auto w_buffer_size = samples * w_sample_size;
  if (r_sample_size < 0 || w_sample_size < 0) {
    return "Unsupported format for convert vectors";
  }
  RCLCPP_DEBUG(audio2_stream::logging::frames(),
    "Creating convert vectors: r_format=%s, w_format=%s, samples=%d, r_sample_size=%d, "
    "w_sample_size=%d, r_buffer_size=%d, w_buffer_size=%d",
    sfg_format_to_string(r_format), sfg_format_to_string(w_format), samples, r_sample_size,
    w_sample_size, r_buffer_size, w_buffer_size);
  // TODO(rkent): I think this should be reserve, not resize
  r_buffer.resize(r_buffer_size);
  w_buffer.resize(w_buffer_size);
  return std::nullopt;
}

namespace
{

// A float sample (full scale +-1) as a signed integer sample, clamped to the integer's range.
// Full scale, or beyond it, would otherwise overflow: wrapping around is heard as a loud click.
template<typename Int>
Int float_to_int(double value)
{
  constexpr double scale = static_cast<double>(std::numeric_limits<Int>::max()) + 1.0;
  const double scaled = std::clamp(value * scale,
      static_cast<double>(std::numeric_limits<Int>::min()),
      static_cast<double>(std::numeric_limits<Int>::max()));
  return static_cast<Int>(scaled);
}

}  // namespace

// Convert audio data between different SfgRwFormat types.
int convert_types(
  SfgRwFormat from_format, SfgRwFormat to_format, const void * in_buffer,
  void * out_buffer, int samples)
{
  const short * in_short = reinterpret_cast<const short *>(in_buffer);
  const int * in_int = reinterpret_cast<const int *>(in_buffer);
  const float * in_float = reinterpret_cast<const float *>(in_buffer);
  const double * in_double = reinterpret_cast<const double *>(in_buffer);

  short * out_short = reinterpret_cast<short *>(out_buffer);
  int * out_int = reinterpret_cast<int *>(out_buffer);
  float * out_float = reinterpret_cast<float *>(out_buffer);
  double * out_double = reinterpret_cast<double *>(out_buffer);

  for (int i = 0; i < samples; ++i) {
    switch(from_format) {
      case SFG_SHORT:
        switch(to_format) {
          case SFG_SHORT:
            out_short[i] = in_short[i];
            break;
          case SFG_INT:
            out_int[i] = static_cast<int>(in_short[i]) << 16;
            break;
          case SFG_FLOAT:
            out_float[i] = static_cast<float>(in_short[i]) / SCALE_S16;
            break;
          case SFG_DOUBLE:
            out_double[i] = static_cast<double>(in_short[i]) / static_cast<double>(SCALE_S16);
            break;
          default:
            return -1;         // Unsupported conversion
        }
        break;
      case SFG_INT:
        switch(to_format) {
          case SFG_SHORT:
            out_short[i] = static_cast<short>(in_int[i] >> 16);
            break;
          case SFG_INT:
            out_int[i] = in_int[i];
            break;
          case SFG_FLOAT:
            out_float[i] = static_cast<float>(in_int[i]) / SCALE_S32;
            break;
          case SFG_DOUBLE:
            out_double[i] = static_cast<double>(in_int[i]) / static_cast<double>(SCALE_S32);
            break;
          default:
            return -1;             // Unsupported conversion
        }
        break;
      case SFG_FLOAT:
        switch(to_format) {
          case SFG_SHORT:
            out_short[i] = float_to_int<short>(in_float[i]);
            break;
          case SFG_INT:
            out_int[i] = float_to_int<int>(in_float[i]);
            break;
          case SFG_FLOAT:
            out_float[i] = in_float[i];
            break;
          case SFG_DOUBLE:
            out_double[i] = static_cast<double>(in_float[i]);
            break;
          default:
            return -1;             // Unsupported conversion
        }
        break;
      case SFG_DOUBLE:
        switch(to_format) {
          case SFG_SHORT:
            out_short[i] = float_to_int<short>(in_double[i]);
            break;
          case SFG_INT:
            out_int[i] = float_to_int<int>(in_double[i]);
            break;
          case SFG_FLOAT:
            out_float[i] = static_cast<float>(in_double[i]);
            break;
          case SFG_DOUBLE:
            out_double[i] = in_double[i];
            break;
          default:
            return -1;             // Unsupported conversion
        }
        break;
      default:
        return -1;         // Unsupported from_format
    }
  }
  return samples;
}
