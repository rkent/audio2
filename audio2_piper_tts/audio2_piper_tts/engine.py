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

"""Piper voices (finding, loading, downloading, synthesis), shared by the server and the worker."""

import json
import logging
from pathlib import Path
import re
from typing import Any, Dict, Iterator, List, Optional, Sequence, Tuple
from urllib.error import HTTPError

from audio2_stream_tts_worker import AudioFormat

_LOGGER = logging.getLogger(__name__)

DEFAULT_VOICE = 'en_US-joe-medium'
# Folder of voices, also the one they are downloaded into, relative to the working directory
DEFAULT_DATA_DIR = '.cache/piper_tts'
# Piper voice names, such as en_US-joe-medium: nothing that could reach outside a data folder
_VOICE_NAME = re.compile(r'[A-Za-z0-9_][A-Za-z0-9_-]*')


def model_id_of(path: Path) -> str:
    """Return the name of the voice whose model or config file is path (VOICE.onnx[.json])."""
    return path.name.removesuffix('.json').removesuffix('.onnx')


class PiperEngine:
    """
    Piper voices, each loaded the first time it is used and then kept.

    A voice is a pair of files, VOICE.onnx and VOICE.onnx.json, in one of data_dirs. voice is
    used for requests that name none; it may also be the path of a model file. Voices that are
    not installed are downloaded into download_dir (by default the first data folder) if
    download is true.
    """

    def __init__(self, data_dirs: Optional[Sequence[str]] = None, voice: str = DEFAULT_VOICE,
                 cuda: bool = False, download: bool = False, download_dir: str = ''):
        # Imported here, as it loads onnxruntime, and the tests replace it
        import piper
        self.piper = piper
        self.data_dirs = [Path(d) for d in (data_dirs or [DEFAULT_DATA_DIR])]
        self.download_dir = Path(download_dir) if download_dir else self.data_dirs[0]
        # Downloaded voices are found where they were put
        if self.download_dir not in self.data_dirs:
            self.data_dirs.append(self.download_dir)
        self.cuda = cuda
        self.download = download
        self.loaded: Dict[str, Any] = {}
        # Model files given by path, rather than found in a data folder
        self.model_paths: Dict[str, Path] = {}
        self.default_voice = voice
        if voice.endswith('.onnx') and Path(voice).is_file():
            self.default_voice = self.load_file(Path(voice))
        elif voice and self.find_model(voice) is not None:
            # Loaded now, so the first request does not wait for it
            self.load(voice)
        else:
            _LOGGER.warning('default voice %s is not in %s', voice, self.folders())

    def folders(self) -> str:
        return ', '.join(str(d.resolve()) for d in self.data_dirs)

    def voices(self) -> List[str]:
        """Return the voices installed in the data folders, or loaded from a model file."""
        names = {model_id_of(path) for data_dir in self.data_dirs
                 for path in data_dir.glob('*.onnx')}
        return sorted(names | set(self.model_paths))

    def find_model(self, voice: str) -> Optional[Path]:
        """Return the model file of voice, or None if it is not installed."""
        if voice in self.model_paths:
            return self.model_paths[voice]
        if not _VOICE_NAME.fullmatch(voice):
            return None
        for data_dir in self.data_dirs:
            path = data_dir / f'{voice}.onnx'
            if path.exists():
                return path
        return None

    def voice_config(self, voice: str) -> Optional[Dict[str, Any]]:
        """Return the contents of voice's VOICE.onnx.json, or None if it has none."""
        path = self.find_model(voice)
        config_path = Path(f'{path}.json') if path is not None else None
        if config_path is None or not config_path.exists():
            return None
        with open(config_path, 'r', encoding='utf-8') as config_file:
            config: Dict[str, Any] = json.load(config_file)
        return config

    def download_voice(self, voice: str, force_redownload: bool = False) -> None:
        """
        Download voice into the download folder, whether or not downloads are on.

        Raise ValueError if voice is not a valid name, or is not a Piper voice.
        """
        if not _VOICE_NAME.fullmatch(voice):
            raise ValueError(f'invalid piper voice {voice!r}')
        from piper.download_voices import download_voice
        self.download_dir.mkdir(parents=True, exist_ok=True)
        _LOGGER.info('downloading voice %s to %s', voice, self.download_dir.resolve())
        try:
            download_voice(voice, self.download_dir, force_redownload=force_redownload)
        except HTTPError as error:
            if error.code == 404:
                raise ValueError(f'there is no piper voice {voice} to download') from None
            raise

    def load(self, voice: str = '') -> Any:
        """
        Return the PiperVoice named voice (or the default), loading it if needed.

        Voices that are not installed are downloaded first if downloads are on. Raise
        ValueError if voice is not a valid name, or is not installed.
        """
        voice = voice or self.default_voice
        if voice in self.loaded:
            return self.loaded[voice]
        if not _VOICE_NAME.fullmatch(voice):
            raise ValueError(f'invalid piper voice {voice!r}')
        path = self.find_model(voice)
        if path is None and self.download:
            self.download_voice(voice)
            path = self.find_model(voice)
        if path is None:
            raise ValueError(f'piper voice {voice} is not installed in {self.folders()}')
        _LOGGER.info('loading voice %s', path)
        self.loaded[voice] = self.piper.PiperVoice.load(path, use_cuda=self.cuda)
        return self.loaded[voice]

    def load_file(self, path: Path) -> str:
        """Load the model file at path; return the voice's name."""
        voice = model_id_of(path)
        self.model_paths[voice] = path
        _LOGGER.info('loading voice %s', path)
        self.loaded[voice] = self.piper.PiperVoice.load(path, use_cuda=self.cuda)
        return voice

    def stream(self, text: str, voice: str = '', speed: Optional[float] = None,
               syn_config: Any = None) -> Tuple[AudioFormat, Iterator[bytes]]:
        """
        Start speaking text; return its format and its 16-bit audio, a sentence at a time.

        speed (1.0 normal, 1.5 faster) scales the voice's length scale, or syn_config's (a
        piper.SynthesisConfig) if it has one. Raises ValueError for a voice that is not
        installed.
        """
        piper_voice = self.load(voice)
        if speed is not None:
            if syn_config is None:
                syn_config = self.piper.SynthesisConfig()
            length_scale = syn_config.length_scale or piper_voice.config.length_scale
            syn_config.length_scale = length_scale / speed
        audio_format = AudioFormat(samplerate=piper_voice.config.sample_rate, channels=1,
                                   sample_format='s16')
        return audio_format, self.sentences(piper_voice, text, syn_config)

    @staticmethod
    def sentences(voice: Any, text: str, syn_config: Any = None) -> Iterator[bytes]:
        """Yield text spoken by voice (a PiperVoice), a sentence at a time, as 16-bit audio."""
        chunks = voice.synthesize(text) if syn_config is None else voice.synthesize(
            text, syn_config)
        for chunk in chunks:
            yield chunk.audio_int16_bytes
