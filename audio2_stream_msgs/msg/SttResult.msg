# Text recognized in an audio stream by a speech-to-text engine (audio2_stt_node)

# stamp: when the speech started (see end_time). frame_id: the stream's (AudioChunk.header)
std_msgs/Header header

# The audio stream: its UUID and description (from its StreamHeader)
unique_identifier_msgs/UUID stream_uuid
string description

# The speech-to-text provider (engine) that recognized it
string provider

string text

# False for a partial result: a guess at speech still going on, which a later result for the
# same speech replaces. True when the speech is complete; the next result is new speech.
bool is_final

# When the speech ended. It started at header.stamp. Each is the header.stamp of the stream's
# first chunk, plus the speech's offset in the stream's audio.
builtin_interfaces/Time end_time

# Language of the text, such as "en", if the engine reports it
string language

# From 0 to 1, or negative if the engine does not report it
float32 confidence
