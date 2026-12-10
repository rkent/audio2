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
Running a text-to-speech engine as an HTTP server node.

Flask, waitress and rclpy are imported only when used, so audio2_stream does not depend on
them; packages with a server do.
"""

import logging
from typing import Any, Callable, Dict, Iterable, Optional, Tuple

from audio2_stream_tts import quiet_http_logging
from audio2_stream_tts.audio import to_wav
from audio2_stream_tts.engine import TtsEngine
from audio2_stream_tts_worker import AudioFormat

_LOGGER = logging.getLogger(__name__)

# synthesize(text, data) for create_app: the audio of text for a request whose JSON body is data
Synthesize = Callable[[str, Dict[str, Any]], Tuple[AudioFormat, Iterable[Any]]]


def request_speed(data: Dict[str, Any]) -> Optional[float]:
    """Return the "speed" of a request's JSON body, or None; raise ValueError if not valid."""
    if data.get('speed') is None:
        return None
    try:
        speed = float(data['speed'])
    except (TypeError, ValueError):
        raise ValueError('speed must be a positive number') from None
    if not speed > 0:
        raise ValueError('speed must be a positive number')
    return speed


def create_app(engine: TtsEngine, name: str, synthesize: Optional[Synthesize] = None,
               voices: Optional[Callable[[], Any]] = None,
               info: Optional[Dict[str, Any]] = None) -> Any:
    """
    Return a Flask app serving engine, whose provider-like name is name ("voca").

    - POST / with a JSON body {"text" (or "input", as OpenAI names it): "...", "voice": "...",
      "speed": 1.0} returns the speech as a WAV file. "voice" and "speed" are optional. A bad
      request gets status 400 and {"error": "..."}, as does a ValueError from the engine;
      other errors get status 500.
    - GET /voices returns {"voices": engine.voices()}.
    - GET /health returns {"status": "ok", "engine": name} and the items of info.

    synthesize(text, data), if given, replaces engine.stream() for POST /, for engines whose
    requests have more fields. voices(), if given, replaces the body of GET /voices. More
    routes can be added to the app returned.
    """
    from flask import Flask, jsonify, request, Response
    app = Flask(name)

    def stream(text: str, data: Dict[str, Any]) -> Tuple[AudioFormat, Iterable[Any]]:
        return engine.stream(text, str(data.get('voice') or ''), request_speed(data))

    speak = synthesize or stream

    @app.route('/', methods=['POST'])
    def app_synthesize() -> Any:
        data = request.get_json(force=True, silent=True)
        if not isinstance(data, dict):
            return jsonify(error='the body must be a JSON object'), 400
        text = str(data.get('input', data.get('text', ''))).strip()
        if not text:
            return jsonify(error='no text provided'), 400
        _LOGGER.debug('request: %s', data)
        try:
            audio_format, pieces = speak(text, data)
            wav = to_wav(audio_format, pieces)
        except ValueError as error:  # An unknown voice, or a bad setting
            return jsonify(error=str(error)), 400
        except Exception as error:  # noqa: B902 - report any failure of the engine
            _LOGGER.exception('synthesis failed')
            return jsonify(error=str(error) or type(error).__name__), 500
        return Response(wav, mimetype='audio/wav')

    @app.route('/voices', methods=['GET'])
    def app_voices() -> Any:
        return jsonify(voices() if voices is not None else {'voices': engine.voices()})

    @app.route('/health', methods=['GET'])
    def app_health() -> Any:
        return jsonify(status='ok', engine=name, **(info or {}))

    return app


def run_server(node_name: str, default_port: int, setup: Callable[[Any], Any],
               args: Any = None) -> None:
    """
    Run an HTTP server node until it is stopped.

    The node has the parameters host (default 127.0.0.1, which serves only this computer; 0.0.0.0
    serves the network), port (default default_port) and debug (log at debug level). setup(node)
    declares the node's other parameters, creates the engine, and returns the app (from
    create_app) to serve.
    """
    import rclpy
    from rclpy.node import Node

    rclpy.init(args=args)
    node = Node(node_name)
    try:
        host = node.declare_parameter('host', '127.0.0.1').value
        port = node.declare_parameter('port', default_port).value
        debug = node.declare_parameter('debug', False).value
        logging.basicConfig(level=logging.DEBUG if debug else logging.INFO)
        quiet_http_logging()
        app = setup(node)

        from waitress import serve
        node.get_logger().info(f'{node_name} listening on {host}:{port}')
        serve(app, host=host, port=port)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
