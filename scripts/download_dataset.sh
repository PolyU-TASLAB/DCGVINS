#!/usr/bin/env bash
set -Eeuo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
EXP="${1:-}"
DEST="${2:-$HOME/dcgvins_datasets}"
case "$EXP" in
 experiment2) M=Agent_M_runtime.bag; N=Agent_N_runtime.bag; KEY_M=uav-m; KEY_N=uav-n;;
 experiment3) M=Agent_M_runtime_1600s.bag; N=Agent_N_runtime_1600s.bag; KEY_M=hand-m; KEY_N=hand-n;;
 *) echo "Usage: $0 experiment2|experiment3 [dataset_root]" >&2; exit 2;;
esac
SRC="$ROOT/dataset/$EXP"
OUT="$DEST/$EXP"
mkdir -p "$OUT/runtime" "$OUT/ground_truth"
cp -a "$SRC/runtime/." "$OUT/runtime/"
cp -a "$SRC/ground_truth/." "$OUT/ground_truth/"
cd "$OUT/runtime"
for pair in "$M:$KEY_M" "$N:$KEY_N"; do
  FILE="Algorithm_Input/${pair%%:*}"
  KEY="${pair#*:}"
  HASH=$(awk -v p="$FILE" '{f=$2; sub(/^\*/,"",f); sub(/^\.\//,"",f); if(f==p) print $1}' SHA256SUMS)
  [[ "$HASH" =~ ^[0-9a-fA-F]{64}$ ]]
  URL=$(sed -n "s/^\[$KEY\]: //p" "$ROOT/README.md")
  [[ "$URL" == https://www.dropbox.com/* ]]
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
(cd "$OUT/ground_truth" && sha256sum -c SHA256SUMS)
echo "DATASET_VERIFIED: $OUT"
