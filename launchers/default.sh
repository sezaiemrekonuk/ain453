#!/bin/bash

source /environment.sh

# initialize launch file
dt-launchfile-init

# YOUR CODE BELOW THIS LINE
# ----------------------------------------------------------------------------


# NOTE: Use the variable DT_REPO_PATH to know the absolute path to your code
# NOTE: Use `dt-exec COMMAND` to run the main process (blocking process)

# source ROS environment
source /opt/ros/noetic/setup.bash 2>/dev/null || source /opt/ros/melodic/setup.bash 2>/dev/null || true

# source Duckietown catkin workspace (provides duckietown_msgs)
source /code/catkin_ws/devel/setup.bash 2>/dev/null || true

# launching precision braking mission
dt-exec python3 -u "${DT_REPO_PATH:-/code/ain453}/packages/precision_braking.py"


# ----------------------------------------------------------------------------
# YOUR CODE ABOVE THIS LINE

# wait for app to end
dt-launchfile-join
