#!/usr/bin/env bash
set -Eeuo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DEST="${2:-$HOME/dcgvins_datasets}"
case "${1:-}" in
  uav|experiment2) EXP=experiment2; NAME=uav; M=Agent_M_UAV.bag; N=Agent_N_UAV.bag; KEY_M=uav-m; KEY_N=uav-n;;
  handheld|experiment3) EXP=experiment3; NAME=handheld; M=Agent_M.bag; N=Agent_N.bag; KEY_M=hand-m; KEY_N=hand-n;;
  *) echo "Usage: $0 uav|handheld [dataset_root]" >&2; exit 2;;
esac
OUT="$DEST/$NAME/runtime"
mkdir -p "$OUT"
cp -a "$ROOT/dataset/$EXP/runtime/." "$OUT/"
cd "$OUT"
for pair in "$M:$KEY_M" "$N:$KEY_N"; do
  FILE="Algorithm_Input/${pair%%:*}"
  KEY="${pair#*:}"
  HASH=$(awk -v p="$FILE" '{f=$2; sub(/^\*/,"",f); sub(/^\.\//,"",f); if(f==p) print $1}' SHA256SUMS)
  [[ "$HASH" =~ ^[0-9a-fA-F]{64}$ ]]
  URL=$(sed -n "s/^\[$KEY\]: //p" "$ROOT/README.md")
  [[ "$URL" == https://www.dropbox.com/* && "$URL" == *dl=0 ]]
  URL="${URL%dl=0}dl=1"
  if [[ -f "$FILE" ]]; then
    printf '%s  %s\n' "$HASH" "$FILE" | sha256sum -c - && continue
    echo "Existing bag failed checksum; move it aside before retrying: $FILE" >&2; exit 1
  fi
  curl --fail --location --retry 3 --output "$FILE.part" "$URL"
  printf '%s  %s\n' "$HASH" "$FILE.part" | sha256sum -c -
  mv "$FILE.part" "$FILE"
done
sha256sum -c SHA256SUMS
echo "DATASET_VERIFIED: $OUT"
