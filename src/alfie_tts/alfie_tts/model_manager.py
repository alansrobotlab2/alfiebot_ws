"""
model_manager — where alfie_tts keeps its Python environment and Libra weights.

Everything lives under ``~/.alfie_tts`` (``ALFIE_TTS_HOME`` overrides):

  venv/                 the interpreter the node runs on: PyTorch (cu132) and the
                        few packages in requirements-libra.txt. Built once by
                        ``ros2 run alfie_tts setup_venv``; ``ALFIE_TTS_VENV``
                        points the node at another one.
  models/libra-tts/     the Libra weights, fetched from Hugging Face on the first
                        start (pinned revision, ~1 GB) and loaded offline after.

The Libra code itself is vendored in ``alfie_tts/libra_tts``.
"""
import os
import shutil
import socket
from pathlib import Path

MODEL_REPO = 'Ekam/Libra-TTS'
MODEL_REVISION = 'a29b9e64155bffd08966f180502ca412cb358c92'
MODEL_FILES = ['config.json', 'tokenizer.json', 'model.safetensors', 'codec.safetensors',
               'LICENSE', 'frontend/en_lexicon.tsv', 'frontend/en_acronyms.txt',
               'frontend/zh_rare_tokens.json']


def home() -> Path:
    return Path(os.environ.get('ALFIE_TTS_HOME', '~/.alfie_tts')).expanduser()


def venv_python() -> Path:
    venv = os.environ.get('ALFIE_TTS_VENV')
    return (Path(venv).expanduser() if venv else home() / 'venv') / 'bin' / 'python'


def default_model_dir() -> Path:
    return home() / 'models' / 'libra-tts'


def model_complete(path) -> bool:
    return all((Path(path) / f).is_file() for f in MODEL_FILES)


def _online(host='huggingface.co', port=443, timeout=3.0) -> bool:
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return True
    except OSError:
        return False


def ensure_model(path=None, log=print) -> Path:
    """The Libra model folder, downloading it once (pinned) if it isn't there.

    Raises RuntimeError when it is missing and can't be fetched.
    """
    path = Path(path).expanduser() if path else default_model_dir()
    if model_complete(path):
        return path
    if not _online():
        raise RuntimeError(f'Libra weights missing at {path} and no internet for the one-time '
                           f'download ({MODEL_REPO}@{MODEL_REVISION[:7]}, ~1 GB)')
    from huggingface_hub import snapshot_download
    log(f'Downloading Libra weights {MODEL_REPO}@{MODEL_REVISION[:7]} to {path} (first run only)')
    path.parent.mkdir(parents=True, exist_ok=True)
    part = path.with_name(path.name + '.part')
    snapshot_download(MODEL_REPO, revision=MODEL_REVISION, local_dir=str(part),
                      allow_patterns=MODEL_FILES)
    if not model_complete(part):
        raise RuntimeError(f'download incomplete in {part}')
    shutil.rmtree(part / '.cache', ignore_errors=True)
    if path.exists():
        shutil.rmtree(path)
    part.rename(path)       # all or nothing: never a half folder at `path`
    return path
