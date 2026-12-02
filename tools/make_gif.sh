#!/bin/sh
# Record the demo mission in the 3D viewer and turn it into a GIF (needs ffmpeg).
#   tools/make_gif.sh [out.gif] [seconds]        defaults: docs/viewer.gif, 40 s (the whole mission)
set -e
out=${1:-docs/viewer.gif}
seconds=${2:-40}
frames=$(mktemp -d)
trap 'rm -rf "$frames"' EXIT

make -s viewer
./build/viewer --frames "$frames" "$seconds"

# the frames are 0.1 s of simulated time apart; 20 fps plays them at 2x real time
ffmpeg -loglevel error -y -framerate 20 -i "$frames/%04d.png" \
    -vf "scale=640:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=128:stats_mode=diff[p];[b][p]paletteuse=dither=none:diff_mode=rectangle" \
    "$out"
echo "wrote $out ($(du -h "$out" | cut -f1))"
