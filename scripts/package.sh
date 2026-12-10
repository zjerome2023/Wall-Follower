#!/usr/bin/env bash
# Run on the laptop. Zips the wall_follower package and copies deploy.sh onto the flash drive.
#   scripts/package.sh /Volumes/<DRIVE>
set -euo pipefail

DEST="${1:-}"
if [ -z "$DEST" ] || [ ! -d "$DEST" ]; then
  echo "Usage: scripts/package.sh /Volumes/<DRIVE>" >&2
  exit 1
fi

REPO="$(cd "$(dirname "$0")/.." && pwd)"
cd "$REPO"

COMMIT="$(git rev-parse --short HEAD 2>/dev/null || echo unknown)"
if [ -n "$(git status --porcelain -- wall_follower 2>/dev/null)" ]; then
  COMMIT="$COMMIT-dirty"
  echo "Warning: wall_follower has uncommitted changes; commit first so logs map to a version." >&2
fi
echo "GIT_COMMIT = '$COMMIT'" > wall_follower/wall_follower/build_info.py

rm -f "$DEST/wall_follower.zip"
COPYFILE_DISABLE=1 zip -rq "$DEST/wall_follower.zip" wall_follower \
  -x '*/__pycache__/*' '*.DS_Store' '*/.pytest_cache/*' '*.pyc'
cp scripts/deploy.sh "$DEST/deploy.sh"

echo "Wrote $DEST/wall_follower.zip and $DEST/deploy.sh (commit $COMMIT)"
