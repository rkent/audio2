# Command to play a file
string path
string topic

# What to do with the file. The default, PLAY_ONCE, plays it once.
int8 PLAY_ONCE = 0 # Play the sound once
int8 PLAY_LOOP = 1 # Play the sound in a loop until a PLAY_STOP request for the same file
int8 PLAY_STOP = 2 # Stop playback of this file (same path, and topic for remote playback)
int8 play_type

# How to handle this stream with respect to other streams; values are StreamHeader.HANDLE_*
uint8 handle 0
