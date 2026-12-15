StreamHeader header

# The audio, in the format that header.encoding, header.sample_rate and header.channels give.
# Empty in the end-of-stream chunk (header.sequence SEQUENCE_EOS).
uint8[] data
