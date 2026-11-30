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

# Adapted from https://github.com/OHF-Voice/piper1-gpl/blob/main/src/piper/http_server.py
# to run as a ROS node rather than a CLI.

"""
Flask web server with HTTP API for Piper.

The same voices are also available to audio2_play_node without HTTP, as the piper worker
(piper_tts_worker.py).
"""

import io
import json
import logging
from pathlib import Path
from typing import Any, Dict, Optional
from urllib.request import urlopen
import wave

_LOGGER = logging.getLogger(__name__)


def create_app(engine: Any, speaker: Optional[int] = None,
               length_scale: Optional[float] = None, noise_scale: Optional[float] = None,
               noise_w_scale: Optional[float] = None, sentence_silence: float = 0.0) -> Any:
    """
    Return the Flask app serving engine, an audio2_piper_tts.engine.PiperEngine.

    speaker and the scales are used for requests that do not give them (None: the voice's
    own), and sentence_silence is the seconds of silence put between sentences.
    """
    from flask import Flask, request
    from piper import SynthesisConfig
    from piper.download_voices import VOICES_JSON
    app = Flask(__name__)

    @app.route('/voices', methods=['GET'])
    def app_voices() -> Dict[str, Any]:
        """List downloaded voices."""
        return {voice: config for voice in engine.voices()
                if (config := engine.voice_config(voice)) is not None}

    @app.route('/all-voices', methods=['GET'])
    def app_all_voices() -> Dict[str, Any]:
        """List all Piper voices from HuggingFace."""
        with urlopen(VOICES_JSON) as response:
            all_voices: Dict[str, Any] = json.load(response)
            return all_voices

    def download(model_id: Optional[str], force_redownload: bool) -> Dict[str, Any]:
        if not model_id:
            raise ValueError('voice is required')
        engine.download_voice(model_id, force_redownload=force_redownload)
        return engine.voice_config(model_id) or {}

    @app.route('/download', methods=['GET'])
    def app_download_get() -> Dict[str, Any]:
        """Download a voice using query parameters."""
        return download(request.args.get('voice'),
                        request.args.get('force_redownload', 'false').lower() == 'true')

    @app.route('/download', methods=['POST'])
    def app_download() -> Dict[str, Any]:
        """Download a voice."""
        data = json.loads(request.data)
        return download(data.get('voice'), data.get('force_redownload', False))

    @app.route('/', methods=['POST'])
    def app_synthesize() -> bytes:
        """Synthesize audio from text."""
        data = json.loads(request.data)
        text = data.get('text', '').strip()
        if not text:
            raise ValueError('No text provided')

        _LOGGER.debug(data)

        req_model_id = data.get('voice', '')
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
                _LOGGER.warning(
                    "Speaker not found: '%s' in %s",
                    req_speaker,
                    voice.config.speaker_id_map.keys(),
                )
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

        _LOGGER.debug("Synthesizing text: '%s' with config=%s", text, syn_config)
        # Whole 16-bit samples, so the sentences after it are not shifted by a byte
        silence = bytes(int(voice.config.sample_rate * sentence_silence) * 2)
        with io.BytesIO() as wav_io:
            wav_file: wave.Wave_write = wave.open(wav_io, 'wb')
            with wav_file:
                wav_file.setframerate(voice.config.sample_rate)
                wav_file.setsampwidth(2)
                wav_file.setnchannels(1)
                for i, audio in enumerate(engine.sentences(voice, text, syn_config)):
                    if i > 0:
                        wav_file.writeframes(silence)
                    wav_file.writeframes(audio)
            return wav_io.getvalue()

    return app


def ros_main(args: Any = None) -> None:
    """ROS2 entry point: run the server, configured by ROS parameters."""
    import rclpy
    from rclpy.node import Node

    from audio2_piper_tts.engine import DEFAULT_DATA_DIR, DEFAULT_VOICE, PiperEngine

    rclpy.init(args=args)
    node = Node('piper_tts_server')
    try:
        host = node.declare_parameter('host', '0.0.0.0').value
        port = node.declare_parameter('port', 5000).value
        model = node.declare_parameter('model', DEFAULT_VOICE).value
        speaker = node.declare_parameter('speaker', -1).value
        length_scale = node.declare_parameter('length_scale', -1.0).value
        noise_scale = node.declare_parameter('noise_scale', -1.0).value
        noise_w_scale = node.declare_parameter('noise_w_scale', -1.0).value
        cuda = node.declare_parameter('cuda', False).value
        sentence_silence = node.declare_parameter('sentence_silence', 0.0).value
        data_dirs = node.declare_parameter('data_dir', [str(Path.cwd() / DEFAULT_DATA_DIR)]).value
        download_dir = node.declare_parameter('download_dir', '').value
        debug = node.declare_parameter('debug', False).value
        auto_download_voices = node.declare_parameter('auto_download_voices', True).value

        logging.basicConfig(level=logging.DEBUG if debug else logging.INFO)
        node.get_logger().info(f'Piper TTS server starting with model "{model}"')
        for data_dir in data_dirs:
            Path(data_dir).mkdir(parents=True, exist_ok=True)

        engine = PiperEngine(data_dirs, voice=model, cuda=cuda, download=auto_download_voices,
                             download_dir=download_dir)
        if model:
            # Fails now, rather than at the first request, if the default voice is missing
            engine.load()

        # A negative value means the voice's own
        app = create_app(
            engine, speaker=speaker if speaker >= 0 else None,
            length_scale=length_scale if length_scale >= 0.0 else None,
            noise_scale=noise_scale if noise_scale >= 0.0 else None,
            noise_w_scale=noise_w_scale if noise_w_scale >= 0.0 else None,
            sentence_silence=sentence_silence)

        from waitress import serve
        node.get_logger().info(f'Piper TTS server listening on {host}:{port}')
        serve(app, host=host, port=port)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    ros_main()
