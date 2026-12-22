#!/usr/bin/env bash
set -eo pipefail
repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
source "$repo/scripts/env.sh"
python3 "$(rospack find listvennichnaya_preview)/scripts/stop_visual_preview.py"
