#!/usr/bin/env bash
# Run on the TurtleBot computer, straight from the flash drive:
#   bash /media/$USER/<DRIVE>/deploy.sh         unzip into ~/wf_ws/src and build
#   bash /media/$USER/<DRIVE>/deploy.sh logs    copy ~/wall_follower_logs (and ~/bags) to the drive
# Override the workspace with WS=/path/to/ws.
set -eo pipefail

DRIVE="$(cd "$(dirname "$0")" && pwd)"
WS="${WS:-$HOME/wf_ws}"

case "${1:-install}" in
  install)
    if [ ! -f "$DRIVE/wall_follower.zip" ]; then
      echo "No wall_follower.zip next to this script" >&2
      exit 1
    fi
    source /opt/ros/humble/setup.bash
    mkdir -p "$WS/src"
    rm -rf "$WS/src/wall_follower"
    unzip -q "$DRIVE/wall_follower.zip" -d "$WS/src"
    cd "$WS"
    rm -rf build/wall_follower install/wall_follower
    colcon build --packages-select wall_follower
    echo
    echo "Built $(cat "$WS/src/wall_follower/wall_follower/build_info.py" 2>/dev/null)"
    echo "Now run:  source $WS/install/setup.bash"
    echo "          ros2 launch wall_follower wall_follower.launch.py run_label=test1"
    ;;
  logs)
    mkdir -p "$DRIVE/wall_follower_logs"
    if [ -d "$HOME/wall_follower_logs" ]; then
      cp -r "$HOME/wall_follower_logs/." "$DRIVE/wall_follower_logs/"
    fi
    if [ -d "$HOME/bags" ]; then
      mkdir -p "$DRIVE/bags"
      cp -r "$HOME/bags/." "$DRIVE/bags/"
    fi
    sync
    echo "Copied logs to $DRIVE"
    ;;
  *)
    echo "Usage: deploy.sh [install|logs]" >&2
    exit 1
    ;;
esac
