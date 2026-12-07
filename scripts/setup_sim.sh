#!/usr/bin/env bash
set -eo pipefail

project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
world="$project_dir/data/line.world"
if [[ $# -gt 0 && "$1" != --prepare-only && "$1" != *":="* ]]; then
    world="$1"
    shift
fi
output_dir="$project_dir/data/sim"

if [[ ! -f "$world" ]]; then
    printf 'Мир не найден: %s\nЗапустите python3 scripts/generate_world.py\n' "$world" >&2
    exit 1
fi

if [[ "${ROS_DISTRO:-}" != jazzy || ! "${AMENT_PREFIX_PATH:-}" ]]; then
    printf 'В терминале Clover2 VM выполните source ~/clover2-dev/install/setup.bash\n' >&2
    exit 1
fi

gz_share="$(ros2 pkg prefix --share clover2_gz_sim)"
render_engine="${CLOVER2_GZ_SIM_RENDER_ENGINE:-ogre}"
python3 "$project_dir/sim/prepare.py" "$world" "$gz_share/worlds/clover2_aruco.sdf" \
    "$output_dir" --render-engine "$render_engine"

if [[ "${1:-}" == "--prepare-only" ]]; then
    exit 0
fi

exec ros2 launch "$project_dir/sim/inspection.launch.py" \
    "data_dir:=$output_dir" "render_engine:=$render_engine" "$@"
