#!/usr/bin/env bash
# Fetches Reachy 2's description packages from Pollen Robotics (Apache-2.0),
# expands the xacro into one flat URDF inside a ROS 2 Humble container, and
# copies the URDF plus the meshes it references into the Unity project.
#
#   tools/robots/fetch_reachy2.sh            # needs git and Docker
#
# Pinned commits keep the import reproducible. Bump them deliberately.
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
DEST="$REPO_ROOT/RoboticsSim/Assets/RoboticsShowcase/Robots/Reachy2"
WORK="${WORK:-$(mktemp -d)}"

PINS="
  reachy2_core@b7000c1255f322826f4d0ad1f1e54d424e55c051
  mobile_base@0efd1e068a7d85de15da18cf1a5b968a63ba7e5b
  orbita2d_control@dc54f7ee24b54407d584ebee15bdb35894c206d0
  orbita3d_control@9e547d616af8487c52c5aff68792a74fbc023d79
  ros2_pollen_toolbox@ee9596683b2acf31d99e282774bf783813f0399c
"

# mobile_base keeps its (unused) meshes in Git LFS; skip them so git-lfs isn't needed.
gitx() { GIT_LFS_SKIP_SMUDGE=1 git -c filter.lfs.smudge= -c filter.lfs.process= -c filter.lfs.required=false "$@"; }

echo "Working in $WORK"
for pin in $PINS; do
  repo="${pin%@*}"; sha="${pin#*@}"
  if [ ! -d "$WORK/src/$repo" ]; then
    gitx clone -q "https://github.com/pollen-robotics/$repo.git" "$WORK/src/$repo"
  fi
  gitx -C "$WORK/src/$repo" -c advice.detachedHead=false checkout -q "$sha"
done

# xacro resolves $(find pkg) through the ament index, so fake a tiny install
# space with one symlink per package rather than building a full workspace.
cat > "$WORK/expand.sh" <<'INNER'
set -e
apt-get update -qq >/dev/null && apt-get install -y -qq ros-humble-xacro >/dev/null 2>&1
source /opt/ros/humble/setup.bash
IDX=/tmp/ws/install
mkdir -p $IDX/share/ament_index/resource_index/packages
for p in $(find /src -name package.xml -path '*description*' -exec dirname {} \;); do
  n=$(basename $p); ln -s $p $IDX/share/$n; touch $IDX/share/ament_index/resource_index/packages/$n
done
export AMENT_PREFIX_PATH=$IDX:$AMENT_PREFIX_PATH
xacro /src/reachy2_core/reachy_description/urdf/reachy.urdf.xacro \
  use_fake_hardware:=true robot_model:=dvt robot_config:=full_kit > /work/reachy2.raw.urdf
INNER
docker run --rm -v "$WORK/src:/src:ro" -v "$WORK:/work" ros:humble-ros-base bash /work/expand.sh

# Rewrite absolute container paths to package:// URIs and copy each mesh to
# <DEST>/<package>/meshes/<file>, the layout URDF importers expect.
mkdir -p "$DEST"
sed -E 's#file:///tmp/ws/install/share/#package://#g' "$WORK/reachy2.raw.urdf" > "$DEST/reachy2.urdf"
grep -o 'package://[^"]*' "$DEST/reachy2.urdf" | sort -u | while read -r uri; do
  rel="${uri#package://}"; pkg="${rel%%/*}"; file="${rel#*/}"
  src=$(find "$WORK/src" -type d -name "$pkg" | head -1)/$file
  [ -f "$src" ] || { echo "  (skipping $uri: commented out upstream)"; continue; }
  mkdir -p "$DEST/$pkg/$(dirname "$file")"
  cp "$src" "$DEST/$pkg/$file"
done
cp "$WORK/src/reachy2_core/LICENSE" "$DEST/LICENSE"
echo "Reachy 2 staged in $DEST"
