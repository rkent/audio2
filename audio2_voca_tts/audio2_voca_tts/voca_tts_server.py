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
Web server with HTTP API for tiny-voca (audio2_stream_tts.server's API).

The same model is also available to audio2_play_node without HTTP, as the voca worker
(voca_tts_worker.py).
"""

from typing import Any

from audio2_stream_tts.server import create_app as create_tts_app
from audio2_stream_tts.server import run_server

DEFAULT_PORT = 5004


def create_app(engine: Any) -> Any:
    """Return the Flask app serving engine, a VocaEngine."""
    return create_tts_app(engine, 'voca', info={'model': str(engine.model_dir)})


def ros_main(args: Any = None) -> None:
    """ROS2 entry point: run the server, configured by ROS parameters."""

    def setup(node: Any) -> Any:
        from audio2_voca_tts.engine import VocaEngine
        model_dir = node.declare_parameter('model_dir', '').value
        voice = node.declare_parameter('voice', '').value
        speed = node.declare_parameter('speed', 1.0).value
        pitch_shift = node.declare_parameter('pitch_shift', 0.0).value
        pitch_range = node.declare_parameter('pitch_range', 1.0).value
        sentence_pause = node.declare_parameter('sentence_pause', 0.0).value
        threads = node.declare_parameter('threads', 0).value
        node.get_logger().info('Loading tiny-voca')
        return create_app(VocaEngine(model_dir, voice=voice, speed=speed,
                                     pitch_shift=pitch_shift, pitch_range=pitch_range,
                                     sentence_pause=sentence_pause, threads=threads))

    run_server('voca_tts_server', DEFAULT_PORT, setup, args)


if __name__ == '__main__':
    ros_main()
