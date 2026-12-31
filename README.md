# FIRA parking workspace

WASD keyboard teleop for [FIRA-2027-simulator](../FIRA-2027-simulator), ROS 2 Humble.

## Build

    source /opt/ros/humble/setup.bash
    cd ~/FIRA-2027-simulator
    MAKEFLAGS=-j1 colcon build --executor sequential
    cd ~/iris_fira_parking_attempt
    colcon build

## Run

Terminal 1, simulator:

    source /opt/ros/humble/setup.bash
    source /usr/share/gazebo/setup.sh
    source ~/FIRA-2027-simulator/install/setup.bash
    ros2 launch fira_arena_worlds e3_parking.launch.py

Terminal 2, teleop (keep this terminal focused):

    source /opt/ros/humble/setup.bash
    source ~/iris_fira_parking_attempt/install/setup.bash
    ros2 run fira_parking wasd_teleop

| Key | Action |
| --- | --- |
| `w` / `s` | drive forward / reverse at 0.5 m/s until changed |
| `a` / `d` | steer left / right one step |
| `c` | centre steering |
| space | stop |
| `q` or Ctrl+C | quit |
