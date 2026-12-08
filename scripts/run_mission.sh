#!/usr/bin/env bash
# Jalankan dari checkout mana pun tanpa harus mengingat PYTHONPATH.
set -euo pipefail
cd "$(dirname "$0")/.."
export PYTHONPATH="${PYTHONPATH:-src}"
exec "${PYTHON:-python3}" -m usv.main "$@"
