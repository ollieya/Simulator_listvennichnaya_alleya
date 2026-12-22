#!/usr/bin/env bash
set -eo pipefail
repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
source "$repo/scripts/env.sh"
python3 "$(rospack find listvennichnaya_preview)/scripts/preview_session.py" "${1:-alley}" "${2:-clean}" "${3:-standard}" --training
