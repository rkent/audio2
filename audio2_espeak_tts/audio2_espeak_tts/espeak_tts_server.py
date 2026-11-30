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
Flask web server with HTTP API for espeak-ng (or espeak).

The same speech is also available to audio2_play_node without HTTP, as the espeak worker
(espeak_tts_worker.py).
"""

import logging
from typing import Any, Optional

from audio2_espeak_tts.espeak import to_wav

DEFAULT_PORT = 5003

_LOGGER = logging.getLogger(__name__)


def create_app(espeak: Any) -> Any:
    """
    Return the Flask app serving espeak, an audio2_espeak_tts.espeak.Espeak.

    POST / with a JSON body {"text" (or "input", as OpenAI names it): "...", "voice": "...",
    "speed": 175} returns the speech as a WAV file. "voice" and "speed" (in words per minute)
    are optional. GET /voices lists the voices, and GET /health reports that the server is up.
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
        speed: Optional[int] = None
        if data.get('speed') is not None:
            try:
                speed = int(float(data['speed']))
            except (TypeError, ValueError):
                return jsonify(error='speed must be a number of words per minute'), 400
            if speed <= 0:
                return jsonify(error='speed must be a number of words per minute'), 400
        try:
            audio_format, audio = espeak.synthesize(text, voice=voice, speed=speed)
        except ValueError as error:  # A voice that is not valid
            return jsonify(error=str(error)), 400
        except RuntimeError as error:  # espeak failed, as it does for an unknown voice
            _LOGGER.warning('%s', error)
            return jsonify(error=str(error)), 500
        return Response(to_wav(audio_format, audio), mimetype='audio/wav')

    @app.route('/voices', methods=['GET'])
    def app_voices() -> Any:
        return jsonify(voices=espeak.voices())

    @app.route('/health', methods=['GET'])
    def app_health() -> Any:
        return jsonify(status='ok', engine='espeak', program=espeak.program)

    return app


def ros_main(args: Any = None) -> None:
    """ROS2 entry point: run the server, configured by ROS parameters."""
    import rclpy
    from rclpy.node import Node

    from audio2_espeak_tts.espeak import Espeak

    rclpy.init(args=args)
    node = Node('espeak_tts_server')
    try:
        host = node.declare_parameter('host', '0.0.0.0').value
        port = node.declare_parameter('port', DEFAULT_PORT).value
        program = node.declare_parameter('program', '').value
        voice = node.declare_parameter('voice', '').value
        speed = node.declare_parameter('speed', 0).value
        debug = node.declare_parameter('debug', False).value

        logging.basicConfig(level=logging.DEBUG if debug else logging.INFO)
        espeak = Espeak(program or None, voice=voice, speed=speed or None)
        app = create_app(espeak)

        from waitress import serve
        node.get_logger().info(f'espeak server listening on {host}:{port}')
        serve(app, host=host, port=port)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    ros_main()
