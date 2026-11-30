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
Web server with HTTP API for KittenTTS (audio2_stream_tts.server's API).

The same model is also available to audio2_play_node without HTTP, as the kitten-tts worker
(kitten_tts_worker.py).
"""

from typing import Any

from audio2_stream_tts.server import create_app as create_tts_app
from audio2_stream_tts.server import run_server

DEFAULT_PORT = 5002


def create_app(engine: Any) -> Any:
    """Return the Flask app serving engine, a KittenEngine."""
    return create_tts_app(engine, 'kitten-tts', info={'model': engine.model})


def ros_main(args: Any = None) -> None:
    """ROS2 entry point: run the server, configured by ROS parameters."""

    def setup(node: Any) -> Any:
        from audio2_kitten_tts.engine import DEFAULT_MODEL, KittenEngine
        model = node.declare_parameter('model', DEFAULT_MODEL).value
        voice = node.declare_parameter('voice', '').value
        speed = node.declare_parameter('speed', 1.0).value
        backend = node.declare_parameter('backend', '').value
        cache_dir = node.declare_parameter('cache_dir', '').value
        node.get_logger().info(f'Loading KittenTTS model {model}')
        return create_app(KittenEngine(model, voice=voice, speed=speed, backend=backend,
                                       cache_dir=cache_dir))

    run_server('kitten_tts_server', DEFAULT_PORT, setup, args)


if __name__ == '__main__':
    ros_main()
