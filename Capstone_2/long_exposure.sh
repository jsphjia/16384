#!/bin/bash
set -euo pipefail

#########################################
# Usage + argument parsing
#########################################

if [[ $# -lt 1 ]]; then
    echo "Usage: $0 <input_video> [output_video] [output_image]"
    exit 1
fi

INPUT="$1"
OUTPUT_VIDEO="${2:-long_exposure.mp4}"
OUTPUT_IMAGE="${3:-long_exposure.png}"

#########################################
# Validate input
#########################################

if [[ ! -f "$INPUT" ]]; then
    echo "Error: Input file '$INPUT' does not exist."
    exit 1
fi

for cmd in ffmpeg ffprobe composite; do
    if ! command -v "$cmd" &>/dev/null ; then
        echo "Error: '$cmd' not found in PATH."
        exit 1
    fi
done

#########################################
# Prepare directories
#########################################

TMPDIR=tmp
mkdir -p "$TMPDIR"

echo "[1/3] Extracting frames..."

#########################################
# Extract frames
#########################################

ffmpeg -y -i "$INPUT" "$TMPDIR/frame_%05d.png" >/dev/null 2>&1

#########################################
# Count frames
#########################################

numframes=$(ffprobe -v error -select_streams v:0 \
            -count_frames -show_entries stream=nb_read_frames \
            -of csv=p=0 "$INPUT") || {
    echo "Error: ffprobe failed."
    exit 1
}

if [[ "$numframes" -eq 0 ]]; then
    echo "Error: No frames detected in input video."
    exit 1
fi

echo "Found $numframes frames."

#########################################
# Accumulate frames
#########################################

echo "[2/3] Accumulating frame brightness (Lighten mode)..."

printf -v first_frame "$TMPDIR/frame_%05d.png" 1
printf -v first_accum "$TMPDIR/accum_%05d.png" 1
cp "$first_frame" "$first_accum"

for ((i=2; i<=numframes; ++i)); do
    printf -v current "$TMPDIR/frame_%05d.png" "$i"
    printf -v prev    "$TMPDIR/accum_%05d.png" "$((i-1))"
    printf -v next    "$TMPDIR/accum_%05d.png" "$i"

    if [[ ! -f "$current" ]]; then
        echo "Warning: Missing frame '$current', skipping."
        continue
    fi

    composite -compose Lighten "$current" "$prev" "$next" 2>/dev/null || {
        echo "Error during composite at frame $i"
        exit 1
    }

    printf "\rAccumulating: %d/%d (%2d%%)" "$i" "$numframes" $((i*100/numframes))
done
echo
echo "Accumulation complete."

#########################################
# Save final composite image
#########################################

FINAL_ACCUM="$TMPDIR/accum_$(printf "%05d" "$numframes").png"
cp "$FINAL_ACCUM" "$OUTPUT_IMAGE"
echo "[3/3] Final composite image saved to '$OUTPUT_IMAGE'"

#########################################
# Build output video
#########################################

echo "[4/4] Building output video '$OUTPUT_VIDEO'..."

ffmpeg -y -f image2 -framerate 30 \
       -i "$TMPDIR/accum_%05d.png" \
       -c:v libx264 -pix_fmt yuv420p "$OUTPUT_VIDEO" >/dev/null 2>&1

echo "Done."
echo "Output video saved to: $OUTPUT_VIDEO"
echo "Final composite image saved to: $OUTPUT_IMAGE"
