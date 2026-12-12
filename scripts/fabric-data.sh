#!/usr/bin/env bash
# Local noncommercial research reference, original CC BY-NC-SA 4.0 license in archive.
set -euo pipefail
cd "$(dirname "$0")/.."
source scripts/env.sh
mkdir -p .local/data
archive=.local/data/mocap.zip
sha=8fa9684e75535d13816b9e1eb6496ac9dd6b428df03a6697b5ca9e0018488942
if [[ ! -f "$archive" ]]; then
  python -m robot.storage --gb .25 curl -fsSL --max-time 150 --max-filesize 180000000 \
    https://fcoltraro.github.io/projects/dataset/tracking_dataset.zip -o "$archive.part"
  echo "$sha  $archive.part" | sha256sum --check -
  mv -n "$archive.part" "$archive"
fi
echo "$sha  $archive" | sha256sum --check -
python -m robot.storage
