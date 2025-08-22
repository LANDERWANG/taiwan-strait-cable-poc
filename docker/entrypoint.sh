#!/bin/bash
set -e

# Source ROS setup
source /opt/ros/jazzy/setup.bash

# Source workspace setup if it exists
if [ -f "/workspace/install/setup.bash" ]; then
    source /workspace/install/setup.bash
fi

# Update rosdep if src directory exists
if [ -d "/workspace/src" ] && [ "$(ls -A /workspace/src)" ]; then
    rosdep update --include-eol-distros || true
    rosdep install --from-paths src --ignore-src -r -y || true
fi

# Set ROS domain ID for network isolation
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}

# Set Python path
export PYTHONPATH="/workspace/src:$PYTHONPATH"

# Execute command
exec "$@"