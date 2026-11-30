#!/usr/bin/env python3
# Copyright (c) 2026 R. Kent James <kent@caspia.com>
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Flask web server with HTTP API for KittenTTS.

The same model is also available to audio2_play_node without HTTP, as the kitten-tts worker
(kitten_tts_worker.py).
"""

import io
import logging
from typing import Any
import wave

import numpy as np

_LOGGER = logging.getLogger(__name__)


def to_wav(samples: np.ndarray, sample_rate: int) -> bytes:
    """Return float32 samples as a 16-bit mono WAV file."""
    audio_int16 = (np.clip(samples, -1.0, 1.0) * 32767).astype(np.int16)
    with io.BytesIO() as buf:
        with wave.open(buf, 'wb') as wf:
            wf.setnchannels(1)
            wf.setsampwidth(2)
            wf.setframerate(sample_rate)
            wf.writeframes(audio_int16.tobytes())
        return buf.getvalue()


def create_app(engine: Any) -> Any:
    """
    Return the Flask app serving engine, a audio2_kitten_tts.engine.KittenEngine.

    POST / with a JSON body {"text" (or "input", as OpenAI names it): "...", "voice": "...",
    "speed": 1.0} returns the speech as a WAV file. "voice" and "speed" are optional.
    GET /voices lists the voices, and GET /health reports that the server is up.
    """
    from flask import Flask, jsonify, request, Response
    app = Flask(__name__)

    @app.route('/', methods=['POST'])
    def app_synthesize() -> Any:
        data = request.get_json(force=True, silent=True)
        if not isinstance(data, dict):
            return jsonify(error='the body must be a JSON object'), 400
        text = str(data.get('input', data.get('text', ''))).strip()
        if not text:
            return jsonify(error='no text provided'), 400
        voice = str(data.get('voice') or '')
        try:
            speed = float(data['speed']) if 'speed' in data else None
            samples = engine.synthesize(text, voice=voice, speed=speed)
        except ValueError as error:  # An unknown voice, or a speed that is not a number
            return jsonify(error=str(error)), 400
        return Response(to_wav(samples, engine.sample_rate), mimetype='audio/wav')

    @app.route('/voices', methods=['GET'])
    def app_voices() -> Any:
        return jsonify(voices=engine.voices())

    @app.route('/health', methods=['GET'])
    def app_health() -> Any:
        return jsonify(status='ok', engine='kitten-tts', model=engine.model)

    return app


def ros_main(args: Any = None) -> None:
    """ROS2 entry point: run the server, configured by ROS parameters."""
    import rclpy
    from rclpy.node import Node

    from audio2_kitten_tts.engine import DEFAULT_MODEL, KittenEngine

    rclpy.init(args=args)
    node = Node('kitten_tts_server')
    try:
        host = node.declare_parameter('host', '0.0.0.0').value
        port = node.declare_parameter('port', 5002).value
        model = node.declare_parameter('model', DEFAULT_MODEL).value
        voice = node.declare_parameter('voice', '').value
        speed = node.declare_parameter('speed', 1.0).value
        backend = node.declare_parameter('backend', '').value
        cache_dir = node.declare_parameter('cache_dir', '').value
        debug = node.declare_parameter('debug', False).value

        logging.basicConfig(level=logging.DEBUG if debug else logging.INFO)
        # Hugging Face's HTTP client logs every request of a model download at INFO
        # (httpx2 from huggingface_hub 2, httpx before it)
        for name in ('httpx', 'httpx2'):
            logging.getLogger(name).setLevel(logging.WARNING)
        node.get_logger().info(f'Loading KittenTTS model {model}')
        engine = KittenEngine(model, voice=voice, speed=speed, backend=backend,
                              cache_dir=cache_dir)
        app = create_app(engine)

        from waitress import serve
        node.get_logger().info(f'KittenTTS server listening on {host}:{port}')
        serve(app, host=host, port=port)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    ros_main()
