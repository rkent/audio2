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
OpenAI-compatible web server with HTTP API for TinyTTS (audio2_stream_tts.server's API).

A request may name its voice as "voice" (OpenAI names map to TinyTTS speakers) or "speaker".
GET /speakers lists the speakers. The same model is also available to audio2_play_node without
HTTP, as the tiny-tts worker (tiny_tts_worker.py).
"""

from typing import Any, Dict, Iterable, Tuple

from audio2_stream_tts.server import create_app as create_tts_app
from audio2_stream_tts.server import request_speed, run_server
from audio2_stream_tts_worker import AudioFormat

DEFAULT_PORT = 5001


def create_app(engine: Any) -> Any:
    """Return the Flask app serving engine, a TinyEngine."""

    def synthesize(text: str, data: Dict[str, Any]) -> Tuple[AudioFormat, Iterable[Any]]:
        voice = str(data.get('voice') or data.get('speaker') or '')
        return engine.stream(text, voice, request_speed(data))

    app = create_tts_app(engine, 'tiny-tts', synthesize=synthesize)

    @app.route('/speakers', methods=['GET'])
    def app_speakers() -> Any:
        return {'speakers': engine.voices()}

    return app


def ros_main(args: Any = None) -> None:
    """ROS2 entry point: run the server, configured by ROS parameters."""

    def setup(node: Any) -> Any:
        from audio2_tiny_tts.engine import DEFAULT_SENTENCE_PAUSE_S, TinyEngine
        checkpoint = node.declare_parameter('checkpoint', '').value
        speaker = node.declare_parameter('speaker', 'MALE').value
        speed = node.declare_parameter('speed', 1.0).value
        sentence_pause = node.declare_parameter('sentence_pause', DEFAULT_SENTENCE_PAUSE_S).value
        cuda = node.declare_parameter('cuda', False).value
        node.get_logger().info('Loading the TinyTTS model')
        return create_app(TinyEngine(checkpoint or None, cuda=cuda, speaker=speaker, speed=speed,
                                     sentence_pause=sentence_pause))

    run_server('tiny_tts_server', DEFAULT_PORT, setup, args)


if __name__ == '__main__':
    ros_main()
