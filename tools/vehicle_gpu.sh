#!/usr/bin/env bash
# The cars around us found on the comma's own GPU while a USB eGPU drives (selfdrive/carrot/vehicle_class_gpu.py).
#   test    parked in P with the eGPU driving: prepare the detector, measure, say whether it may be turned on
#   on, off, status
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
export PYTHONPATH="$PWD${PYTHONPATH:+:$PYTHONPATH}"
exec python3 -m openpilot.selfdrive.carrot.vehicle_class_gpu "$@"
