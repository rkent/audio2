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
Flask web server with HTTP API for TinyTTS.

The same model is also available to audio2_play_node without HTTP, as the tiny-tts worker
(tiny_tts_worker.py).
"""

import io
import json
import logging
from typing import Any
import wave

import numpy as np
import rclpy
from rclpy.node import Node

from . import engine

_LOGGER = logging.getLogger(__name__)


def _to_wav(samples: np.ndarray) -> bytes:
    """Return float32 samples as a 16-bit mono WAV file."""
    audio_int16 = (samples * 32767).astype(np.int16)
    with io.BytesIO() as buf:
        with wave.open(buf, 'wb') as wf:
            wf.setnchannels(1)
            wf.setsampwidth(2)
            wf.setframerate(engine.SAMPLE_RATE)
            wf.writeframes(audio_int16.tobytes())
        return buf.getvalue()


class TinyTtsServerNode(Node):
    """ROS2 Node that runs the TinyTTS HTTP server using ROS parameters."""

    def __init__(self) -> None:
        super().__init__('tiny_tts_server')

        # Declare ROS parameters
        self.declare_parameter('host', '0.0.0.0')
        self.declare_parameter('port', 5001)
        self.declare_parameter('checkpoint', '')
        self.declare_parameter('speaker', 'MALE')
        self.declare_parameter('speed', 1.0)
        self.declare_parameter('cuda', False)
        self.declare_parameter('debug', False)

        # Read parameter values
        host = self.get_parameter('host').get_parameter_value().string_value
        port = self.get_parameter('port').get_parameter_value().integer_value
        checkpoint_str = (
            self.get_parameter('checkpoint').get_parameter_value().string_value
        )
        default_speaker = (
            self.get_parameter('speaker').get_parameter_value().string_value
        )
        default_speed = (
            self.get_parameter('speed').get_parameter_value().double_value
        )
        use_cuda = self.get_parameter('cuda').get_parameter_value().bool_value
        debug = self.get_parameter('debug').get_parameter_value().bool_value

        logging.basicConfig(level=logging.DEBUG if debug else logging.INFO)
        self.get_logger().info('TinyTTS server starting...')
        tts = engine.load_model(checkpoint_str or None, use_cuda)

        # Imported here, so the worker, which shares this package, does not need Flask
        from flask import Flask, request, Response
        app = Flask(__name__)

        @app.route('/', methods=['POST'])
        def app_synthesize() -> Response:
            """
            Synthesize audio from text (OpenAI-compatible TTS endpoint).

            Expected JSON body::

                {
                    "text": "Hello world",
                    "speaker": "MALE",   # optional
                    "speed": 1.0         # optional, 1.5=faster, 0.7=slower
                }

            Returns a response with the WAV audio.
            """
            print('Received request:', request.data)
            data = json.loads(request.data)
            text: str = data.get('input', data.get('text', '')).strip()
            if not text:
                raise ValueError('No text provided')

            _LOGGER.debug(data)

            # OpenAI voice names map to TinyTTS speakers where possible
            speaker = engine.resolve_speaker(
                data.get('voice', data.get('speaker', default_speaker)), default_speaker)
            speed: float = float(data.get('speed', default_speed))

            samples = engine.synthesize_pcm(tts, text, speaker=speaker, speed=speed)
            return Response(_to_wav(samples), mimetype='audio/wav')

        @app.route('/speakers', methods=['GET'])
        def app_speakers():
            """List available speakers."""
            return {'speakers': engine.SPEAKERS}

        @app.route('/health', methods=['GET'])
        def app_health():
            """Health check endpoint."""
            return {'status': 'ok', 'engine': 'tiny-tts'}

        self._app = app
        self._host = host
        self._port = port

    def start_server(self) -> None:
        """Start the waitress WSGI server (blocking)."""
        from waitress import serve
        self.get_logger().info(
            f'TinyTTS server listening on {self._host}:{self._port}'
        )
        serve(self._app, host=self._host, port=self._port)


def ros_main(args: Any = None) -> None:
    """ROS2 entry point for TinyTtsServerNode."""
    rclpy.init(args=args)
    node = TinyTtsServerNode()
    node.start_server()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    ros_main()
