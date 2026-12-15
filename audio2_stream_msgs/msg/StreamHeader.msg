# This header is sent with every audio chunk.

# How to handle this stream with respect to other streams.
uint8 HANDLE_MIX=0     # Mix with any existing streams (default).
uint8 HANDLE_MUTE=1    # Mute any existing streams while this stream plays.
uint8 HANDLE_QUEUE=2   # Queue behind any existing streams.
uint8 HANDLE_CANCEL=3  # Cancel any existing streams and play this one.
uint8 HANDLE_IGNORE=4  # Ignore (don't play) this stream if others are playing.
uint8 handle 0

# Description of this stream, for example filename of a sound effect, or "microphone".
string description

# Volume to apply at sink
float32 volume

# UUID to identify this stream. For example, the same file played multiple times
# would have a different UUID for each playback.
unique_identifier_msgs/UUID uuid

# Sequence of this audio chunk in the stream identified by the uuid.
uint32 SEQUENCE_EOS=0xFFFFFFFF  # End of stream marker.
uint32 sequence

# Format of the chunk's audio (AudioChunk.data). The raw encodings are interleaved samples, at
# sample_rate frames per second with channels samples per frame. ENCODING_SNDFILE data is a
# complete sound file in any format libsndfile reads (such as WAV or FLAC), which gives its own
# sample rate and channel count; sample_rate and channels then describe it too.
uint8 ENCODING_PCM_S16LE=0  # 16-bit signed integers, little-endian (default)
uint8 ENCODING_PCM_F32LE=1  # 32-bit floats, little-endian, full scale +-1
uint8 ENCODING_SNDFILE=2    # A sound file
uint8 encoding 0
uint32 sample_rate
uint16 channels

# ROS2 timestamp when this chunk started. For a capture, this would be the 
# time this audio was captured. For playback, this would be when this message was sent.
builtin_interfaces/Time chunk_start_time
