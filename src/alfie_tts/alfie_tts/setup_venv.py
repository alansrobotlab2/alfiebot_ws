#!/usr/bin/env python3
"""
setup_venv — build the alfie_tts node's Python environment, then fetch the weights.

    ros2 run alfie_tts setup_venv            # ~/.alfie_tts/venv (ALFIE_TTS_VENV overrides)
    ros2 run alfie_tts setup_venv --force    # rebuild it from scratch

Run once per machine after `colcon build` (and after changing venv-packages.txt).
Uses uv when it is installed (fast, shares its cache), else venv + pip. The venv
is made from the system python3 so it matches ROS Jazzy's compiled modules.
Then downloads the pinned Libra weights (model_manager) and checks CUDA.
"""
import argparse
import os
import shutil
import subprocess
import sys
from pathlib import Path

from alfie_tts import model_manager as mm

SYSTEM_PYTHON = '/usr/bin/python3'


def packages():
    """[(spec, index_url or None)] from venv-packages.txt in the package share."""
    from ament_index_python.packages import get_package_share_directory
    path = Path(get_package_share_directory('alfie_tts')) / 'venv-packages.txt'
    out = []
    for line in path.read_text().splitlines():
        line = line.split('#', 1)[0].strip()
        if line:
            parts = line.split()
            out.append((parts[0], parts[1] if len(parts) > 1 else None))
    return out


def run(cmd):
    print('+', ' '.join(cmd), flush=True)
    subprocess.run(cmd, check=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--force', action='store_true', help='delete and rebuild the venv')
    args = ap.parse_args()

    py = mm.venv_python()
    venv = py.parent.parent
    if args.force and venv.exists():
        shutil.rmtree(venv)
    uv = shutil.which('uv') or (str(Path('~/.local/bin/uv').expanduser())
                                if Path('~/.local/bin/uv').expanduser().exists() else None)
    if not py.exists():
        venv.parent.mkdir(parents=True, exist_ok=True)
        run([uv, 'venv', '-q', '-p', SYSTEM_PYTHON, str(venv)] if uv
            else [SYSTEM_PYTHON, '-m', 'venv', str(venv)])
    by_index = {}
    for spec, index in packages():
        by_index.setdefault(index, []).append(spec)
    for index, specs in by_index.items():
        if uv:
            cmd = [uv, 'pip', 'install', '-q', '--python', str(py)]
            cmd += ['--index-url', index] if index else []
        else:
            cmd = [str(py), '-m', 'pip', 'install', '-q']
            cmd += ['--index-url', index] if index else []
        run(cmd + specs)

    model = mm.ensure_model()
    print(f'Libra weights: {model}', flush=True)
    env = dict(os.environ, ALFIE_TTS_REEXEC='1')
    run([str(py), '-c', 'import torch, numpy, sounddevice; '
         'print("torch", torch.__version__, "cuda", torch.cuda.is_available(), '
         '"numpy", numpy.__version__)'])
    subprocess.run([str(py), '-c', 'from alfie_tts.libra_tts import LibraTTS'], check=True, env=env)
    print(f'alfie_tts venv ready: {py}')


if __name__ == '__main__':
    sys.exit(main())
