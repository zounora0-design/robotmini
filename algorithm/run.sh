#!/usr/bin/env bash
# Start inside WSL. Build in the Linux user's cache, not in the simulation project.
set -e
cd -- "$(dirname -- "$0")"
source /opt/ros/jazzy/setup.bash
if [[ -f "$HOME/robomini_sim/ros2_ws/install/setup.bash" ]]; then
    source "$HOME/robomini_sim/ros2_ws/install/setup.bash"
fi
folder_id=$(printf '%s' "$PWD" | sha256sum | cut -c 1-12)
build_dir="$HOME/.cache/robomini-lamp/$folder_id"
cmake -S "$PWD" -B "$build_dir" -DCMAKE_BUILD_TYPE=Release
cmake --build "$build_dir" --parallel 2
exec "$build_dir/lamp_viewer"
