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
Web server with HTTP API for espeak-ng or espeak (audio2_stream_tts.server's API).

A request's "speed" is in words per minute. The same speech is also available to
audio2_play_node without HTTP, as the espeak worker (espeak_tts_worker.py).
"""

from typing import Any

from audio2_espeak_tts.engine import EspeakEngine
from audio2_stream_tts.server import create_app as create_tts_app
from audio2_stream_tts.server import run_server

DEFAULT_PORT = 5003


def create_app(espeak: Any) -> Any:
    """Return the Flask app serving espeak, an EspeakEngine."""
    return create_tts_app(espeak, 'espeak', info={'program': espeak.program})


def ros_main(args: Any = None) -> None:
    """ROS2 entry point: run the server, configured by ROS parameters."""

    def setup(node: Any) -> Any:
        program = node.declare_parameter('program', '').value
        voice = node.declare_parameter('voice', '').value
        speed = node.declare_parameter('speed', 0).value
        return create_app(EspeakEngine(program or None, voice=voice, speed=speed or None))

    run_server('espeak_tts_server', DEFAULT_PORT, setup, args)


if __name__ == '__main__':
    ros_main()
