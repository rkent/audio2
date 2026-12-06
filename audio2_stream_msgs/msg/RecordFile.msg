# Command to start or stop recording the audio streams on a topic to sound files
# (audio2_record_node)

# File name pattern for the recordings; empty for the node's file_pattern parameter.
# Placeholders: {time}, {description}, {uuid}, {n} (see doc/Nodes/audio2_record_node.md).
# The extension chooses the format: .wav, .flac, .ogg, .opus or .mp3.
string path

# Topic of AudioChunk messages to record; empty for the node's first audio_topics entry
string topic

int8 RECORD_START = 0  # Record each stream on the topic, until RECORD_STOP for the topic
int8 RECORD_STOP = 1   # Stop recording the topic, closing its files
int8 command

# Most audio recorded from each stream, in seconds, over all its files; the rest of a longer
# stream is not recorded. 0 for the node's max_seconds parameter.
float32 max_seconds

# Longest file in seconds; a longer stream continues in a new file. 0 for the node's
# split_seconds parameter.
float32 split_seconds
