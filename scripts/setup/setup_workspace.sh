#!/bin/bash

# Taiwan Strait Cable PoC - Workspace Setup Script

set -e

echo "Setting up Taiwan Strait Cable PoC workspace..."

# Source ROS2
source /opt/ros/jazzy/setup.bash

# Update rosdep
echo "Updating rosdep..."
rosdep update --include-eol-distros

# Install dependencies
echo "Installing ROS2 dependencies..."
cd /workspace
rosdep install --from-paths src --ignore-src -r -y

# Build workspace
echo "Building workspace..."
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release --parallel-workers $(nproc)

# Source workspace
source install/setup.bash

# Create necessary directories
echo "Creating data directories..."
mkdir -p data/{synthetic,models,calibration}
mkdir -p data/synthetic/{images,masks,labels,annotations}

# Download or create placeholder models
echo "Setting up models..."
mkdir -p data/models
echo "# Cable detection models go here" > data/models/README.md

# Set permissions
chmod +x scripts/synthetic_data/*.py
chmod +x scripts/evaluation/*.py

echo "Workspace setup complete!"
echo ""
echo "To use the workspace:"
echo "  source install/setup.bash"
echo ""
echo "To run the simulation:"
echo "  ros2 launch cable_tracking_bringup full_simulation.launch.py"