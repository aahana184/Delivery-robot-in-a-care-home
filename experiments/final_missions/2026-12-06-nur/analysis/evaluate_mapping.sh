#!/usr/bin/env bash
set -euo pipefail
if [ "$#" -ne 5 ]; then
  echo 'Usage: bash evaluate_mapping.sh FROZEN_REPO RUN_DIR STAGE OUTPUT_DIR TOOL' >&2
  echo 'STAGE: handover | exploration-end | termination; TOOL: compare_maps | mapping_accuracy | mapping_completeness | occupancy_agreement | dimension_accuracy' >&2
  exit 2
fi
FROZEN_REPO="$(cd "$1" && pwd)"
RUN_DIR="$(cd "$2" && pwd)"
STAGE="$3"
RESULT_DIR="$4"
TOOL_NAME="$5"
case "$STAGE" in handover|exploration-end|termination) ;; *) exit 2;; esac
case "$TOOL_NAME" in compare_maps|mapping_accuracy|mapping_completeness|occupancy_agreement|dimension_accuracy) ;; *) exit 2;; esac
MAP_FILE="$RUN_DIR/$STAGE-map-verified.yaml"
if [ ! -f "$MAP_FILE" ]; then echo "This stage was not recorded/achieved: $MAP_FILE" >&2; exit 2; fi
read -r ALIGN_X ALIGN_Y ALIGN_YAW < <(python3 - "$RUN_DIR/offline-alignment.json" "$MAP_FILE" <<'PY'
import json,math,sys,yaml
x,y,yaw=json.load(open(sys.argv[1]))['world_from_map']
origin_yaw=yaml.safe_load(open(sys.argv[2]))['origin'][2]
if not all(math.isfinite(v) for v in (x,y,yaw,origin_yaw)):raise ValueError('Invalid registration')
if abs(yaw)>1e-6 or abs(origin_yaw)>1e-6:
 raise ValueError('The existing CLI is translation-only. Use Fatima\'s full-planar helpers before evaluating this rotated recording.')
print(x,y,yaw)
PY
)
python3 "$FROZEN_REPO/experiments/mapping_evaluation/$TOOL_NAME.py" \
  --map "$MAP_FILE" --output "$RESULT_DIR" --offset-x "$ALIGN_X" --offset-y "$ALIGN_Y"
