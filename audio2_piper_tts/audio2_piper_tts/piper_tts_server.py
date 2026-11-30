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

# The Piper-specific routes and request fields are adapted from
# https://github.com/OHF-Voice/piper1-gpl/blob/main/src/piper/http_server.py

"""
Web server with HTTP API for Piper (audio2_stream_tts.server's API, and Piper's own).

Beyond the common API, a request may give "speaker" or "speaker_id" (for voices with several
speakers), "length_scale", "noise_scale" and "noise_w_scale"; GET /voices returns each
installed voice's config, GET /all-voices lists every Piper voice, and GET or POST /download
downloads one. The same voices are also available to audio2_play_node without HTTP, as the
piper worker (piper_tts_worker.py).
"""

import json
import logging
from pathlib import Path
from typing import Any, Dict, Iterable, Optional, Tuple
from urllib.request import urlopen

from audio2_stream_tts.audio import join_sentences, silence
from audio2_stream_tts.server import create_app as create_tts_app
from audio2_stream_tts.server import request_speed, run_server
from audio2_stream_tts_worker import AudioFormat

DEFAULT_PORT = 5000

_LOGGER = logging.getLogger(__name__)


def create_app(engine: Any, speaker: Optional[int] = None,
               length_scale: Optional[float] = None, noise_scale: Optional[float] = None,
               noise_w_scale: Optional[float] = None, sentence_silence: float = 0.0) -> Any:
    """
    Return the Flask app serving engine, an audio2_piper_tts.engine.PiperEngine.

    speaker and the scales are used for requests that do not give them (None: the voice's
    own), and sentence_silence is the seconds of silence put between sentences.
    """
    from flask import jsonify, request
    from piper import SynthesisConfig
    from piper.download_voices import VOICES_JSON

    def synthesize(text: str, data: Dict[str, Any]) -> Tuple[AudioFormat, Iterable[Any]]:
        req_model_id = str(data.get('voice') or '')
        try:
            voice = engine.load(req_model_id)
        except Exception as error:  # Not installed (or not downloaded), or not a voice name
            _LOGGER.warning('Voice not found: %s (%s). Using default voice.', req_model_id,
                            error)
            voice = engine.load()

        speaker_id: Optional[int] = data.get('speaker_id')
        if (voice.config.num_speakers > 1) and (speaker_id is None):
            req_speaker = data.get('speaker')
            if req_speaker:
                speaker_id = voice.config.speaker_id_map.get(req_speaker)
            if speaker_id is None:
                _LOGGER.warning("Speaker not found: '%s' in %s", req_speaker,
                                voice.config.speaker_id_map.keys())
                speaker_id = speaker if speaker is not None else 0
        if (speaker_id is not None) and (speaker_id > voice.config.num_speakers):
            speaker_id = 0

        def setting(name: str, default: Optional[float], voice_value: float) -> float:
            return float(data.get(name, default if default is not None else voice_value))

        syn_config = SynthesisConfig(
            speaker_id=speaker_id,
            length_scale=setting('length_scale', length_scale, voice.config.length_scale),
            noise_scale=setting('noise_scale', noise_scale, voice.config.noise_scale),
            noise_w_scale=setting('noise_w_scale', noise_w_scale, voice.config.noise_w_scale),
        )
        speed = request_speed(data)
        if speed is not None:
            syn_config.length_scale /= speed
        _LOGGER.debug("Synthesizing text: '%s' with config=%s", text, syn_config)
        audio_format = AudioFormat(samplerate=voice.config.sample_rate, channels=1,
                                   sample_format='s16')
        sentences = ([audio] for audio in engine.sentences(voice, text, syn_config))
        return audio_format, join_sentences(sentences, silence(audio_format, sentence_silence))

    def installed_voices() -> Dict[str, Any]:
        """Return the config of each installed voice."""
        return {voice: config for voice in engine.voices()
                if (config := engine.voice_config(voice)) is not None}

    app = create_tts_app(engine, 'piper', synthesize=synthesize, voices=installed_voices)

    @app.route('/all-voices', methods=['GET'])
    def app_all_voices() -> Any:
        """List all Piper voices from HuggingFace."""
        with urlopen(VOICES_JSON) as response:
            return jsonify(json.load(response))

    def download(model_id: Any, force_redownload: bool) -> Any:
        if not model_id:
            return jsonify(error='voice is required'), 400
        try:
            engine.download_voice(str(model_id), force_redownload=force_redownload)
        except ValueError as error:  # Not a voice name
            return jsonify(error=str(error)), 400
        return jsonify(engine.voice_config(str(model_id)) or {})

    @app.route('/download', methods=['GET'])
    def app_download_get() -> Any:
        """Download a voice using query parameters."""
        return download(request.args.get('voice'),
                        request.args.get('force_redownload', 'false').lower() == 'true')

    @app.route('/download', methods=['POST'])
    def app_download() -> Any:
        """Download a voice."""
        data = request.get_json(force=True, silent=True)
        if not isinstance(data, dict):
            return jsonify(error='the body must be a JSON object'), 400
        return download(data.get('voice'), bool(data.get('force_redownload', False)))

    return app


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
