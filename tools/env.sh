# Source this in every new Ubuntu window: source ~/mediguard_ws/tools/env.sh
source /opt/ros/humble/setup.bash
[ -f ~/mediguard_ws/install/setup.bash ] && source ~/mediguard_ws/install/setup.bash
export PYTHONPATH=$HOME/mediguard_ws/tools/linux_webots:$PYTHONPATH
