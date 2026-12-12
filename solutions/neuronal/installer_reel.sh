#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
python3 -m venv .venv-reel
.venv-reel/bin/python -m pip install -r requirements_reel.txt
