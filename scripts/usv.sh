#!/usr/bin/env bash
set -euo pipefail

usage() {
  cat <<'EOF'
Run 'scripts/usv.sh <tool> --help' for tool options.
Tools: run, replay, dummy, sitl, live, check, record, hsv, tune, test
EOF
}

if (($# == 0)) || [[ "$1" == "help" || "$1" == "--help" || "$1" == "-h" ]]; then
  usage
  exit 0
fi

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec "${PYTHON:-python3}" "$root/scripts/usv_cli.py" "$@"
