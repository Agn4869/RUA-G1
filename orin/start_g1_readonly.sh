#!/usr/bin/env bash
set -euo pipefail
umask 077
cd "$(dirname "$0")/.."
: "${RUA_READ_TOKEN:?Set local read credential first}"
exec .venv-orin/bin/python -B -s -X utf8 orin/g1_lab.py serve "$@"
