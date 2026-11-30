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

"""The TinyTTS model (with torch): loading it, and synthesizing with it, for engine.TinyEngine."""

import logging
from pathlib import Path
from typing import List, Optional

from ament_index_python.packages import get_package_share_directory
from ament_index_python.packages import PackageNotFoundError
import numpy as np
from tiny_tts import TinyTTS
from tiny_tts.nn import commons
from tiny_tts.text import phonemes_to_ids
from tiny_tts.text.english import grapheme_to_phoneme, normalize_text
from tiny_tts.utils.config import ADD_BLANK, SAMPLING_RATE, SPK2ID
import torch

_LOGGER = logging.getLogger(__name__)

# TinyTTS output: mono, at this rate (44100 Hz)
SAMPLE_RATE: int = SAMPLING_RATE
SPEAKERS: List[str] = list(SPK2ID.keys())
DEFAULT_SPEAKER = 'MALE'


def vendored_checkpoint() -> Optional[str]:
    """Return the path of the G.pth checkpoint installed by tiny_tts_vendor, if any."""
    try:
        share_dir = get_package_share_directory('tiny_tts_vendor')
    except PackageNotFoundError:
        return None
    checkpoint = Path(share_dir) / 'checkpoints' / 'G.pth'
    return str(checkpoint) if checkpoint.is_file() else None


def check_checkpoint(model: TinyTTS, checkpoint_path: str) -> None:
    """
    Raise ValueError unless the checkpoint holds every weight of the model, in its shape.

    TinyTTS loads a checkpoint leniently: weights that are missing or the wrong shape are
    skipped with a printed warning, and left random. A checkpoint for another version of the
    model then loads "successfully" and produces noise.
    """
    state = torch.load(checkpoint_path, map_location='cpu')['model']
    weights = {key[7:] if key.startswith('module.') else key: value
               for key, value in state.items()}
    model_state = model.model.state_dict()

    def fits(key: str, shape: torch.Size) -> bool:
        if key in weights:
            return weights[key].shape == shape
        # After loading, TinyTTS folds each weight-normalized layer's weight_g and weight_v
        # into one weight, the shape of weight_v
        if key.endswith('.weight'):
            stem = key[:-len('weight')]
            return (stem + 'weight_g' in weights and stem + 'weight_v' in weights and
                    weights[stem + 'weight_v'].shape == shape)
        return False

    wrong = [key for key, value in model_state.items() if not fits(key, value.shape)]
    if wrong:
        raise ValueError(
            f'Checkpoint {checkpoint_path} does not fit this TinyTTS model: {len(wrong)} of '
            f'{len(model_state)} weights are missing or the wrong shape (the first is '
            f"'{wrong[0]}'). It is probably for another version of TinyTTS.")


def load_model(checkpoint: Optional[str] = None, cuda: bool = False) -> TinyTTS:
    """
    Load the TinyTTS model.

    Without a checkpoint, uses the one installed by tiny_tts_vendor; failing that, TinyTTS
    downloads it from Hugging Face. CUDA is used if requested and available. Raises ValueError
    if the checkpoint does not fit the model.
    """
    if cuda and torch.cuda.is_available():
        device = 'cuda'
    else:
        if cuda:
            _LOGGER.warning('CUDA requested but not available, falling back to CPU')
        device = 'cpu'
    checkpoint_path = checkpoint or vendored_checkpoint()
    _LOGGER.info('Loading TinyTTS model (device=%s, checkpoint=%s)', device,
                 checkpoint_path or 'auto')
    model = TinyTTS(checkpoint_path=checkpoint_path, device=device)
    if checkpoint_path:
        check_checkpoint(model, checkpoint_path)
    _LOGGER.info('TinyTTS model loaded')
    return model


def resolve_speaker(name: str, default: str = DEFAULT_SPEAKER) -> str:
    """
    Return the TinyTTS speaker for a requested voice name.

    Matches case-insensitively, so OpenAI-style lower-case names work; an empty or unknown
    name gives the default.
    """
    if name in SPK2ID:
        return name
    if name.upper() in SPK2ID:
        return name.upper()
    if name:
        _LOGGER.warning("Unknown speaker '%s', using '%s'", name, default)
    return default


def synthesize_pcm(model: TinyTTS, text: str, speaker: str = DEFAULT_SPEAKER,
                   speed: float = 1.0) -> np.ndarray:
    """Run TinyTTS inference on text; return float32 samples from -1.0 to 1.0."""
    _LOGGER.debug('Synthesizing: %s', text)
    normalized = normalize_text(text)
    phones, tones, _ = grapheme_to_phoneme(normalized)
    phone_ids, tone_ids, lang_ids = phonemes_to_ids(phones, tones, 'EN')

    if ADD_BLANK:
        phone_ids = commons.insert_blanks(phone_ids, 0)
        tone_ids = commons.insert_blanks(tone_ids, 0)
        lang_ids = commons.insert_blanks(lang_ids, 0)

    device = model.device
    x = torch.LongTensor(phone_ids).unsqueeze(0).to(device)
    x_lengths = torch.LongTensor([len(phone_ids)]).to(device)
    tone = torch.LongTensor(tone_ids).unsqueeze(0).to(device)
    language = torch.LongTensor(lang_ids).unsqueeze(0).to(device)
    sid = torch.LongTensor([SPK2ID.get(speaker, 0)]).to(device)
    bert = torch.zeros(1024, len(phone_ids)).to(device).unsqueeze(0)
    ja_bert = torch.zeros(768, len(phone_ids)).to(device).unsqueeze(0)

    with torch.no_grad():
        audio, *_ = model.model.infer(
            x, x_lengths, sid, tone, language, bert, ja_bert,
            noise_scale=0.667,
            noise_scale_w=0.8,
            length_scale=1.0 / speed,
        )
    return np.clip(audio[0, 0].cpu().numpy(), -1.0, 1.0).astype(np.float32)
