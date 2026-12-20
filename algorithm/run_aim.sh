#!/usr/bin/env bash
# Start inside WSL. This builds and runs the task 3 aim node.
# Keep one simulator instance running before starting this node.
set -e
cd -- "$(dirname -- "$0")"
source /opt/ros/jazzy/setup.bash
if [[ -f "$HOME/robomini_sim/ros2_ws/install/setup.bash" ]]; then
    source "$HOME/robomini_sim/ros2_ws/install/setup.bash"
fi
folder_id=$(printf '%s' "$PWD" | sha256sum | cut -c 1-12)
build_dir="$HOME/.cache/robomini-lamp/$folder_id"
cmake -S "$PWD" -B "$build_dir" -DCMAKE_BUILD_TYPE=Release
cmake --build "$build_dir" --target lamp_aim --parallel 2
exec "$build_dir/lamp_aim" "$@"
