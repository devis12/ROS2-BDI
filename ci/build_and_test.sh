#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/lyrical/setup.bash
set -u

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
workspace="$(mktemp -d "${TMPDIR:-/tmp}/ros2-bdi-lyrical.XXXXXX")"
source_dir="$workspace/src"
mkdir -p "$source_dir/ROS2-BDI"
tar -C "$repo_root" --exclude=.git -cf - . | tar -C "$source_dir/ROS2-BDI" -xf -

vcs import --shallow "$source_dir" < "$repo_root/ci/ros2_lyrical.repos"

if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  rosdep init
fi
rosdep update
# TODO: Include Webots runtime dependencies when Lyrical packages are available in CI.
apt-get update
rosdep install \
  --from-paths "$source_dir" \
  --ignore-src \
  --rosdistro lyrical \
  --skip-keys webots_ros2_driver \
  -r \
  -y

colcon build \
  --base-paths "$source_dir" \
  --packages-skip webots_ros2_simulations \
  --event-handlers console_direct+

colcon test \
  --base-paths "$source_dir" \
  --packages-skip webots_ros2_simulations \
  --event-handlers console_direct+
colcon test-result --verbose
