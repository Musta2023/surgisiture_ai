#!/usr/bin/env bash
set -euo pipefail
export CUDNN_CONV_WSCAP_DBG="${CUDNN_CONV_WSCAP_DBG:-128}"
cd -- "$(dirname -- "$0")"
exec .venv/bin/python -u camera_pipeline.py "$@"
