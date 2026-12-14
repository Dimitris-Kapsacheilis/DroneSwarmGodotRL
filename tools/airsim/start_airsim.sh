#!/usr/bin/env bash
set -euo pipefail

here=$(cd -- "$(dirname -- "$0")" && pwd)
settings=mirror_settings.json
low_quality=false
forward=()
for arg in "$@"; do
    case "$arg" in
        --shared-arena) settings=shared_arena_settings.json ;;
        --low-quality) low_quality=true ;;
        *) forward+=("$arg") ;;
    esac
done

cd -- "${AIRSIM_NH_DIR:-$HOME/obstacle-detection-sim/AirSimBinaries/AirSimNH/LinuxNoEditor}"
launch=(./AirSimNH.sh "-settings=$here/$settings" -windowed
    "-ResX=${AIRSIM_RESX:-1600}" "-ResY=${AIRSIM_RESY:-900}")
if [[ "$low_quality" == true ]]; then
    quality="sg.ShadowQuality 0,sg.PostProcessQuality 0,sg.EffectsQuality 0,sg.FoliageQuality 0,sg.ViewDistanceQuality 0,sg.AntiAliasingQuality 0,sg.TextureQuality 0,r.ScreenPercentage 65"
else
    quality="sg.ShadowQuality 3,sg.PostProcessQuality 3,sg.EffectsQuality 3,sg.FoliageQuality 3,sg.ViewDistanceQuality 3,sg.AntiAliasingQuality 3,sg.TextureQuality 3,sg.ShadingQuality 3,sg.ResolutionQuality 100,r.ScreenPercentage 100"
fi
launch+=("-ExecCmds=$quality,r.VSync 0")
exec bash "${launch[@]}" "${forward[@]}"
