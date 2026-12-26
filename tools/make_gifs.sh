#!/usr/bin/env bash
set -e
if [ "$#" -ne 5 ]; then
  echo "usage: $0 video.mp4 takeoff_start house1_start house2_start house3_start"
  exit 1
fi
src="$1"
out="$(cd "$(dirname "$0")/.." && pwd)/docs/media"
mkdir -p "$out"

palette="split[a][b];[a]palettegen=max_colors=128[p];[b][p]paletteuse=dither=bayer:bayer_scale=4"

ffmpeg -y -v error -i "$src" -vf "setpts=PTS/8,fps=12,scale=640:-1:flags=lanczos,$palette" -loop 0 "$out/overview.gif"

clip() {
  ffmpeg -y -v error -ss "$2" -t 9 -i "$src" -vf "fps=10,scale=640:-1:flags=lanczos,$palette" -loop 0 "$out/$1.gif"
}

clip takeoff-pick "$2"
clip house-1 "$3"
clip house-2 "$4"
clip house-3 "$5"

ls -lh "$out"/*.gif
