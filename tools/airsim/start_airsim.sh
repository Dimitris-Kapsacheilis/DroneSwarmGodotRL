#!/usr/bin/env bash
set -euo pipefail

here=$(cd -- "$(dirname -- "$0")" && pwd)
settings=mirror_settings.json
if [[ "${1:-}" == --shared-arena ]]; then
    settings=shared_arena_settings.json
    shift
fi

cd -- "${AIRSIM_NH_DIR:-$HOME/obstacle-detection-sim/AirSimBinaries/AirSimNH/LinuxNoEditor}"
exec bash ./AirSimNH.sh -settings="$here/$settings" -windowed -ResX=960 -ResY=600 \
    -ExecCmds="sg.ShadowQuality 0,sg.PostProcessQuality 0,sg.EffectsQuality 0,sg.FoliageQuality 0,sg.ViewDistanceQuality 0,r.ScreenPercentage 65,r.VSync 0" "$@"
