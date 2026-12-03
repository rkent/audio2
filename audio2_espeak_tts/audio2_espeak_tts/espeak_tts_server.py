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
