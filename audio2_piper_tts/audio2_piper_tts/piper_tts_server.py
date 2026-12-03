#!/usr/bin/env python3
# Copyright (c) 2026 R. Kent James <kent@caspia.com>
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.

# The Piper-specific request fields are adapted from
# https://github.com/OHF-Voice/piper1-gpl/blob/main/src/piper/http_server.py

"""
Web server with HTTP API for Piper (audio2_stream_tts.server's API).

Beyond the common API, a request may give "speaker" or "speaker_id" (for voices with several
speakers), "length_scale", "noise_scale" and "noise_w_scale". The same voices are also
available to audio2_play_node without HTTP, as the piper worker (piper_tts_worker.py).
"""

from pathlib import Path
from typing import Any, Dict, Iterable, Optional, Tuple

from audio2_stream_tts.audio import join_sentences, silence
from audio2_stream_tts.server import create_app as create_tts_app
from audio2_stream_tts.server import request_speed, run_server
from audio2_stream_tts_worker import AudioFormat

DEFAULT_PORT = 5000


def speaker_id_of(config: Any, data: Dict[str, Any], default: Optional[int]) -> Optional[int]:
    """
    Return the speaker of a request (JSON body data) to a voice whose config is config.

    "speaker_id" (a number) or "speaker" (a name) chooses one, or else default, or else the
    voice's first. Voices with one speaker have no speaker id (None). Raise ValueError for a
    speaker the voice does not have.
    """
    if config.num_speakers <= 1:
        return None
    if data.get('speaker_id') is not None:
        try:
            speaker_id = int(data['speaker_id'])
        except (TypeError, ValueError):
            raise ValueError('speaker_id must be a whole number') from None
    elif data.get('speaker'):
        speaker_id = config.speaker_id_map.get(str(data['speaker']))
        if speaker_id is None:
            raise ValueError(f"unknown speaker {data['speaker']!r}; the voice has "
                             f"{', '.join(config.speaker_id_map)}")
    else:
        speaker_id = default if default is not None else 0
    if not 0 <= speaker_id < config.num_speakers:
        raise ValueError(f'speaker_id must be from 0 to {config.num_speakers - 1}')
    return speaker_id


def create_app(engine: Any, speaker: Optional[int] = None,
               length_scale: Optional[float] = None, noise_scale: Optional[float] = None,
               noise_w_scale: Optional[float] = None, sentence_silence: float = 0.0) -> Any:
    """
    Return the Flask app serving engine, an audio2_piper_tts.engine.PiperEngine.

    speaker and the scales are used for requests that do not give them (None: the voice's
    own), and sentence_silence is the seconds of silence put between sentences.
    """
    from piper import SynthesisConfig

    def synthesize(text: str, data: Dict[str, Any]) -> Tuple[AudioFormat, Iterable[Any]]:
        voice = str(data.get('voice') or '')
        config = engine.load(voice).config  # Raises ValueError for a voice not installed

        def setting(name: str, default: Optional[float], voice_value: float) -> float:
            value = data.get(name, default if default is not None else voice_value)
            try:
                return float(value)
            except (TypeError, ValueError):
                raise ValueError(f'{name} must be a number') from None

        syn_config = SynthesisConfig(
            speaker_id=speaker_id_of(config, data, speaker),
            length_scale=setting('length_scale', length_scale, config.length_scale),
            noise_scale=setting('noise_scale', noise_scale, config.noise_scale),
            noise_w_scale=setting('noise_w_scale', noise_w_scale, config.noise_w_scale),
        )
        audio_format, sentences = engine.stream(text, voice, request_speed(data), syn_config)
        return audio_format, join_sentences(([audio] for audio in sentences),
                                            silence(audio_format, sentence_silence))

    return create_tts_app(engine, 'piper', synthesize=synthesize)


def ros_main(args: Any = None) -> None:
    """ROS2 entry point: run the server, configured by ROS parameters."""

    def setup(node: Any) -> Any:
        from audio2_piper_tts.engine import DEFAULT_DATA_DIR, DEFAULT_VOICE, PiperEngine
        model = node.declare_parameter('model', DEFAULT_VOICE).value
        speaker = node.declare_parameter('speaker', -1).value
        length_scale = node.declare_parameter('length_scale', -1.0).value
        noise_scale = node.declare_parameter('noise_scale', -1.0).value
        noise_w_scale = node.declare_parameter('noise_w_scale', -1.0).value
        cuda = node.declare_parameter('cuda', False).value
        sentence_silence = node.declare_parameter('sentence_silence', 0.0).value
        data_dirs = node.declare_parameter('data_dir', [str(Path.cwd() / DEFAULT_DATA_DIR)]).value
        download_dir = node.declare_parameter('download_dir', '').value
        auto_download_voices = node.declare_parameter('auto_download_voices', True).value

        node.get_logger().info(f'Piper TTS server starting with model "{model}"')
        for data_dir in data_dirs:
            Path(data_dir).mkdir(parents=True, exist_ok=True)
        engine = PiperEngine(data_dirs, voice=model, cuda=cuda, download=auto_download_voices,
                             download_dir=download_dir)
        if model:
            # Fails now, rather than at the first request, if the default voice is missing
            engine.load()

        # A negative value means the voice's own
        return create_app(
            engine, speaker=speaker if speaker >= 0 else None,
            length_scale=length_scale if length_scale >= 0.0 else None,
            noise_scale=noise_scale if noise_scale >= 0.0 else None,
            noise_w_scale=noise_w_scale if noise_w_scale >= 0.0 else None,
            sentence_silence=sentence_silence)

    run_server('piper_tts_server', DEFAULT_PORT, setup, args)


if __name__ == '__main__':
    ros_main()
