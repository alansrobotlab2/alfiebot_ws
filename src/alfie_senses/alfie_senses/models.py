"""
The models alfie_senses runs, kept on local disk (Alfie works offline).

``ros2 run alfie_senses fetch_models`` downloads them once, while online, into
``~/alfiebot_ws/models/<name>/`` and checks every file's sha256 against the
hub. The nodes only ever load from there; a missing model is logged with this
command and that node's feature stays off.

  vitpose   usyd-community/vitpose-base-simple (Apache-2.0): 17 COCO body
            keypoints per person box, 256x192 input.
  ast       MIT/ast-finetuned-audioset-10-10-0.4593 (BSD-3): AudioSet's 527
            sound classes from 16 kHz audio.
"""
import hashlib
import os
import sys

MODEL_ROOT = os.path.expanduser('~/alfiebot_ws/models')
MODELS = {
    'vitpose': ('usyd-community/vitpose-base-simple',
                ['config.json', 'preprocessor_config.json', 'model.safetensors']),
    'ast': ('MIT/ast-finetuned-audioset-10-10-0.4593',
            ['config.json', 'preprocessor_config.json', 'model.safetensors']),
}


def model_dir(name, root=MODEL_ROOT):
    return os.path.join(root, name)


def missing(name, root=MODEL_ROOT):
    """Files of ``name`` not on disk ([] = ready)."""
    _, files = MODELS[name]
    return [f for f in files if not os.path.isfile(os.path.join(model_dir(name, root), f))]


def _sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def fetch(name, root=MODEL_ROOT):
    from huggingface_hub import HfApi, hf_hub_download
    repo, files = MODELS[name]
    info = HfApi().model_info(repo, files_metadata=True)
    meta = {s.rfilename: s for s in info.siblings}
    out = model_dir(name, root)
    os.makedirs(out, exist_ok=True)
    for f in files:
        dst = os.path.join(out, f)
        want = meta[f].lfs.sha256 if meta[f].lfs else None
        if os.path.isfile(dst) and (want is None or _sha256(dst) == want):
            print(f'{name}/{f}: present')
            continue
        tmp = hf_hub_download(repo, f, revision=info.sha)
        if want is not None and _sha256(tmp) != want:
            raise SystemExit(f'{name}/{f}: sha256 mismatch, not installed')
        part = dst + '.part'
        with open(tmp, 'rb') as src, open(part, 'wb') as d:
            d.write(src.read())
        os.replace(part, dst)
        print(f'{name}/{f}: installed ({os.path.getsize(dst) / 1e6:.1f} MB)')


def main():
    names = sys.argv[1:] or list(MODELS)
    for n in names:
        if n not in MODELS:
            raise SystemExit(f'unknown model {n!r}; known: {", ".join(MODELS)}')
        fetch(n)
    print(f'models in {MODEL_ROOT}')


if __name__ == '__main__':
    main()
