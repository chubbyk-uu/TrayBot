#!/usr/bin/env bash
# 逐帧从带时间戳的状态生成 30 FPS 实录，保留首帧、中间帧和末帧。
set -euo pipefail
shopt -s nullglob
cd "$(dirname "$0")/.."
source_run=$1
target=$2
shift 2
gui=${GUI:-./build-ui/traybot}
if [[ $(realpath -m "$target") != "$PWD/run/"* || -e $target || -e $target.mp4 ]]; then
    echo "Use a new video path under run/" >&2
    exit 2
fi
mkdir -p "$(dirname "$target")"
"$gui" replay --run "$source_run" --out "$target" --fps 30 --frames "$target/frames" "$@"
frames=("$target/frames/"*.png)
n=${#frames[@]}
((n > 0)) || { echo "No rendered video frames" >&2; exit 1; }
ffmpeg -nostdin -hide_banner -loglevel error -framerate 30 -i "$target/frames/%06d.png" \
  -c:v libx264 -pix_fmt yuv420p -crf 17 -preset medium -threads 6 -movflags +faststart "$target.mp4"
ffprobe -v error -show_entries stream=codec_name,width,height,avg_frame_rate,duration,nb_frames -of json "$target.mp4" >"$target/video.json"
ffmpeg -nostdin -v error -xerror -i "$target.mp4" -f null -
grep -Fq "\"nb_frames\": \"$n\"" "$target/video.json"
cp "${frames[0]}" "$target/start.png"
cp "${frames[n/2]}" "$target/middle.png"
cp "${frames[n-1]}" "$target/end.png"
# Only remove generated frame files after encoding and complete decoding checks.
if [[ ${KEEP_FRAMES:-0} == 0 ]]; then
    rm -- "${frames[@]}"
    rmdir "$target/frames"
fi
echo "$target.mp4  $n frames"
