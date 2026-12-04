#!/bin/bash
# On the Pi, as orca, no sudo (deploy.sh runs it over SSH): uv in ~/.local/bin, the venv ~/rig/venv
# with the Mac rig venv's packages (requirements-pi.txt) and torch / torchvision from PyTorch's CPU
# index. Idempotent; the download cache is cleaned afterwards (the SD card is small).
set -euo pipefail
RIG=${RIG_DIR:-$HOME/rig}
HERE=$(cd "$(dirname "$0")" && pwd)
export PATH=$HOME/.local/bin:$PATH
if ! command -v uv >/dev/null; then
    curl -LsSf https://astral.sh/uv/install.sh | env UV_NO_MODIFY_PATH=1 sh
fi
[ -x "$RIG/venv/bin/python" ] || uv venv --python 3.12 "$RIG/venv"
PY=$RIG/venv/bin/python
uv pip install --python "$PY" --index-url https://download.pytorch.org/whl/cpu torch==2.15.0 torchvision==0.29.2
uv pip install --python "$PY" -r "$HERE/requirements-pi.txt"
# orca_core and orca_ui themselves, editable on the deployed code without dependencies: their package
# metadata (the console's version, its changelog) exists; the code is the same as on PYTHONPATH.
uv pip install --python "$PY" --no-deps -e "$RIG/code/orca_core" -e "$RIG/code/orca_ui"
uv cache clean >/dev/null 2>&1 || true
"$PY" -c "import torch, cv2, numpy, fastapi, serial; print('venv ok: python', __import__('sys').version.split()[0], 'torch', torch.__version__, 'cv2', cv2.__version__)"
