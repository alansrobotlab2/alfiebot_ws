"""
models — the face models, kept on the robot so Alfie works offline.

The node only ever loads local files from ``MODEL_DIR``; it never downloads.
Fetch them once, while online, with::

    ros2 run alfie_face fetch_face_models [--dir ~/face_models]

Each file is checked against its sha256 and written atomically.
"""
import argparse
import hashlib
import os
import sys
import urllib.request
from pathlib import Path

MODEL_DIR = '~/face_models'
ZOO = 'https://github.com/opencv/opencv_zoo/raw/main/models/'
# file name -> (url, sha256). YuNet 2022mar is the version OpenCV 4.6 loads.
MODELS = {
    'face_detection_yunet_2022mar.onnx': (
        ZOO + 'face_detection_yunet/face_detection_yunet_2022mar.onnx',
        '50ef07f702a31741ca46a4c0d947773b64143b9362780237bf0d427d6c79bab7'),
    'face_recognition_sface_2021dec.onnx': (
        ZOO + 'face_recognition_sface/face_recognition_sface_2021dec.onnx',
        '0ba9fbfa01b5270c96627c4ef784da859931e02f04419c829e83484087c34e79'),
}
YUNET, SFACE = MODELS


def missing(model_dir=MODEL_DIR):
    d = Path(model_dir).expanduser()
    return [name for name in MODELS if not (d / name).is_file()]


def fetch(model_dir=MODEL_DIR, log=print):
    d = Path(model_dir).expanduser()
    d.mkdir(parents=True, exist_ok=True)
    for name, (url, sha) in MODELS.items():
        path = d / name
        if path.is_file():
            got = hashlib.sha256(path.read_bytes()).hexdigest()
            log(f'{name}: present' + ('' if got == sha else f' (sha256 {got} != expected)'))
            continue
        log(f'{name}: downloading {url}')
        part = path.with_suffix('.part')
        with urllib.request.urlopen(url, timeout=60) as r, open(part, 'wb') as f:
            while chunk := r.read(1 << 20):
                f.write(chunk)
        got = hashlib.sha256(part.read_bytes()).hexdigest()
        if got != sha:
            part.unlink()
            raise RuntimeError(f'{name}: checksum mismatch ({got})')
        os.replace(part, path)
        log(f'{name}: saved to {path}')


def main(argv=None):
    ap = argparse.ArgumentParser(description='Fetch the face models once, for offline use.')
    ap.add_argument('--dir', default=MODEL_DIR)
    args = ap.parse_args(argv)
    try:
        fetch(args.dir)
    except Exception as e:  # noqa: BLE001 - report and exit non-zero
        print(f'error: {e}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
