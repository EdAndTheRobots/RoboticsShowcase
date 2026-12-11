#!/bin/bash
# Records everything Reachy 2 sees to ros2/recordings/<name>, as an MCAP bag.
# Ctrl-C stops it. Raw video is about 260 MB for every second at full rate.
#   ros2/record.sh my_run
set -e
NAME=${1:?usage: $0 <name>}
CONTAINER=${CONTAINER:-ros2}
QOS=/ros2_ws/install/reachy_vision/share/reachy_vision/config/record_qos.yaml
TOPICS=(
  /teleop_camera/left_image/image_raw  /teleop_camera/left_image/image_raw/camera_info
  /teleop_camera/right_image/image_raw /teleop_camera/right_image/image_raw/camera_info
  /camera/color/image_raw /camera/color/camera_info
  /camera/depth/image_raw /camera/depth/camera_info
  /reachy/joint_states /clock /tf /tf_static
)
TTY=$([ -t 0 ] && echo -it || true)
# exec, so that Ctrl-C reaches the recorder and it can finish the file properly
exec docker exec $TTY "$CONTAINER" /entrypoint.sh ${SECONDS_TO_RECORD:+timeout -s INT "$SECONDS_TO_RECORD"} \
  ros2 bag record -s mcap -o "/recordings/$NAME" --max-cache-size 1000000000 \
  --qos-profile-overrides-path "$QOS" --topics "${TOPICS[@]}"
