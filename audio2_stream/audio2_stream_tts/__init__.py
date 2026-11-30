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
Code shared by the text-to-speech packages of audio2 (audio2_espeak_tts and others).

Each such package has an engine (engine.TtsEngine), and offers it two ways: as a worker that
audio2_play_node runs itself (worker.run_worker), and as an HTTP server (server.create_app and
server.run_server). Modules:

- engine: the interface every engine provides
- audio: audio pieces, silence, pauses between sentences, and WAV files
- text: splitting text into sentences
- worker: running an engine as a worker of audio2_play_node
- server: running an engine as an HTTP server node
- testing: running a worker in tests, and reading what it sends
"""

import logging

# Loggers of the HTTP clients that Hugging Face downloads use (httpx2 from huggingface_hub 2,
# httpx before it), which log every request at INFO
HTTP_CLIENT_LOGGERS = ('httpx', 'httpx2')


def quiet_http_logging() -> None:
    """Log only warnings and errors of the HTTP clients that model downloads use."""
    for name in HTTP_CLIENT_LOGGERS:
        logging.getLogger(name).setLevel(logging.WARNING)
