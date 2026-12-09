#!/usr/bin/env bash
set -euo pipefail

usage() {
  cat <<'EOF'
Run 'scripts/usv.sh <tool> --help' for tool options.
Tools: setup, run, replay, dummy, sitl, live, check, record, hsv, tune, test
The project .venv is selected automatically; missing requirements are installed on first run.
EOF
}

if (($# == 0)) || [[ "$1" == "help" || "$1" == "--help" || "$1" == "-h" ]]; then
  usage
  exit 0
fi

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
setup_only=false
if [[ "$1" == "setup" ]]; then
  setup_only=true
  shift
  if (($# != 0)); then
    echo "Usage: bash scripts/usv.sh setup" >&2
    exit 2
  fi
fi

if [[ -n "${PYTHON:-}" ]]; then
  python_bin="$PYTHON"
elif [[ -n "${VIRTUAL_ENV:-}" && -x "$VIRTUAL_ENV/bin/python" ]]; then
  python_bin="$VIRTUAL_ENV/bin/python"
else
  python_bin="$root/.venv/bin/python"
  if [[ ! -x "$python_bin" ]]; then
    if command -v uv >/dev/null 2>&1; then
      uv venv --python python3 "$root/.venv"
    else
      python3 -m venv "$root/.venv"
    fi
  fi
fi

if ! "$python_bin" -c 'import sys; sys.exit(0 if sys.version_info >= (3, 10) else 1)'; then
  echo "Python 3.10 or newer is required: $python_bin" >&2
  exit 1
fi

missing_modules() {
  "$python_bin" -c '
import importlib.util
modules = ("cv2", "numpy", "openvino", "ultralytics", "torch", "torchvision",
           "pymavlink", "serial", "yaml", "pytest")
missing = [name for name in modules if importlib.util.find_spec(name) is None]
print(" ".join(missing))
'
}

install_requirements() {
  echo "[setup] Installing CPU-only PyTorch and project requirements; first setup may take a while."
  if command -v uv >/dev/null 2>&1; then
    uv pip install --python "$python_bin" \
      --index-url https://download.pytorch.org/whl/cpu --no-deps torch torchvision
    uv pip install --python "$python_bin" -r "$root/requirements.txt"
  else
    if ! "$python_bin" -m pip --version >/dev/null 2>&1; then
      "$python_bin" -m ensurepip --upgrade
    fi
    "$python_bin" -m pip install \
      --index-url https://download.pytorch.org/whl/cpu --no-deps torch torchvision
    "$python_bin" -m pip install -r "$root/requirements.txt"
  fi
}

if [[ "$setup_only" == true ]]; then
  install_requirements
else
  missing="$(missing_modules)"
  if [[ -n "$missing" ]]; then
    echo "[setup] Missing packages: $missing"
    install_requirements
  fi
fi

missing="$(missing_modules)"
if [[ -n "$missing" ]]; then
  echo "[setup] Requirements still missing after installation: $missing" >&2
  exit 1
fi

if [[ "$setup_only" == true ]]; then
  echo "[setup] Environment is ready: $python_bin"
  exit 0
fi

exec "$python_bin" "$root/scripts/usv_cli.py" "$@"
