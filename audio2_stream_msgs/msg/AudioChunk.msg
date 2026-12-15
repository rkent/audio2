# A piece of an audio stream.

# stamp: when the sender published the chunk, by its clock. For a capture, that is soon after
# the chunk's audio was captured.
# frame_id: where the audio was heard or is to be played, such as the frame of the microphone
# that captured it; empty if it has none (a sound file, or a sender not given one).
std_msgs/Header header

# The stream the chunk belongs to, its place in it, and the format of its audio
StreamHeader stream

# The audio, in the format that stream.encoding, stream.sample_rate and stream.channels give.
# Empty in the end-of-stream chunk (stream.sequence SEQUENCE_EOS).
uint8[] data
