# Run in every new terminal:  source ~/city_car_sim/env.sh
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/lyrical/setup.bash
[ -f "$ROOT/install/setup.bash" ] && source "$ROOT/install/setup.bash"
# ROS nodes start with the system Python, so they need the path to the project's own packages
export PYTHONPATH="$(echo "$ROOT"/venv/lib/python3*/site-packages):$PYTHONPATH"
