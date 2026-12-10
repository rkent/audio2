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
HTTP server of WhisperLiveKit's speech-to-text, with OpenAI's transcription request.

audio2_stt_node reaches it through its wlk template (provider wlk), which sends each utterance
to POST /v1/audio/transcriptions (see server.py).
"""

import logging
import sys
from typing import Any, List, Sequence

DEFAULT_PORT = 8000
# Where models are downloaded, relative to the working directory, as audio2's other engines
# keep theirs in .cache/<name>
DEFAULT_CACHE_DIR = '.cache/whisperlivekit'


def wlk_argv(model: str = '', language: str = '', backend: str = '', backend_policy: str = '',
             model_cache_dir: str = '', extra_args: Sequence[str] = ()) -> List[str]:
    """Return WhisperLiveKit's command-line options for the node's parameters ('' to omit)."""
    argv: List[str] = []
    for option, value in (('--model', model), ('--lan', language), ('--backend', backend),
                          ('--backend-policy', backend_policy),
                          ('--model_cache_dir', model_cache_dir)):
        if value:
            argv += [option, value]
    return argv + [arg for arg in extra_args if arg]


def ros_main(args: Any = None) -> None:
    """ROS2 entry point: load the model, then serve until stopped."""
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter

    rclpy.init(args=args)
    node = Node('wlk_stt_server')
    status = 0
    try:
        host: str = node.declare_parameter('host', '127.0.0.1').value
        port: int = node.declare_parameter('port', DEFAULT_PORT).value
        debug: bool = node.declare_parameter('debug', False).value
        # A string array with no default; unset, it is None
        extra_args: Any = node.declare_parameter('extra_args', Parameter.Type.STRING_ARRAY).value
        argv = wlk_argv(
            model=node.declare_parameter('model', 'base').value,
            language=node.declare_parameter('language', '').value,
            backend=node.declare_parameter('backend', '').value,
            backend_policy=node.declare_parameter('backend_policy', '').value,
            model_cache_dir=node.declare_parameter('model_cache_dir', DEFAULT_CACHE_DIR).value,
            extra_args=extra_args or [])
        logging.basicConfig(level=logging.DEBUG if debug else logging.INFO)
        # WhisperLiveKit logs each request's stream at info level, and the HTTP clients that
        # download models log each of their requests
        for name in ('whisperlivekit', 'httpx', 'httpx2', 'httpcore', 'httpcore2'):
            logging.getLogger(name).setLevel(logging.DEBUG if debug else logging.WARNING)
        if not debug:
            # The simulstreaming backend warns on each request that it has no end-of-word
            # (CIF) model, which is what it is meant to do without one
            logging.getLogger('whisperlivekit.simul_whisper.eow_detection').setLevel(
                logging.ERROR)

        from audio2_wlk_stt.engine import WlkTranscriber
        from audio2_wlk_stt.server import create_app
        device: str = node.declare_parameter('device', 'cpu').value
        node.get_logger().info(f'Loading WhisperLiveKit on {device} with: {" ".join(argv)}')
        transcriber = WlkTranscriber(argv, device)
        app = create_app(transcriber, info={'model': transcriber.model,
                                            'backend': transcriber.backend,
                                            'language': transcriber.language})

        import uvicorn
        logger = node.get_logger()

        class Server(uvicorn.Server):
            """uvicorn's server, saying once it listens (launch files wait for the line)."""

            async def startup(self, sockets: Any = None) -> None:
                await super().startup(sockets)
                if self.started:
                    logger.info(f'wlk_stt_server listening on {host}:{port}')

        Server(uvicorn.Config(app, host=host, port=port,
                              log_level='debug' if debug else 'warning')).run()
    except KeyboardInterrupt:
        pass
    except (ImportError, ValueError) as error:
        node.get_logger().fatal(str(error))
        status = 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(status)


if __name__ == '__main__':
    ros_main()
