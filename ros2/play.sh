#!/bin/bash
# Plays a recording back through ROS 2, as if the robot were live. Stop Unity first.
# Space pauses, Ctrl-C stops. Extra options go to `ros2 bag play`.
#   ros2/play.sh my_run
#   ros2/play.sh my_run --rate 0.5 --loop
set -e
NAME=${1:?usage: $0 <name> [options]}
shift
CONTAINER=${CONTAINER:-ros2}
TTY=$([ -t 0 ] && echo -it || true)
HERE=$(cd "$(dirname "$0")" && pwd)
if [ ! -d "$HERE/recordings/$NAME" ]; then
  echo "There's no recording called $NAME. You have:"
  ls "$HERE/recordings"
  exit 1
fi
echo "Checking that Unity isn't playing too (a few seconds)..."
if docker exec "$CONTAINER" /entrypoint.sh timeout 4 ros2 topic echo --once /clock >/dev/null 2>&1; then
  echo "Something is already sending frames. Stop Play mode in Unity (or the other playback) and try again."
  exit 1
fi
echo "Playing $NAME in real time: it takes as long as the recording did. Ctrl-C stops it."
# /tf is left out because robot_state_publisher works it out again from the joints
exec docker exec $TTY "$CONTAINER" /entrypoint.sh ros2 bag play "/recordings/$NAME" \
  --exclude-topics /tf /tf_static "$@"
