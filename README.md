# FIRA parking workspace

WASD keyboard teleop for [FIRA-2027-simulator](../FIRA-2027-simulator), ROS 2 Humble.

## Build

`src/hdbscan_cpp` is a git submodule. After cloning, run `git submodule update --init`.

    cd iris_fira_parking_attempt/
    colcon build --symlink-install

## Run

> Note: The simulator must be running before launching.

### Keyboard teleop

    source /opt/ros/humble/setup.bash
    source iris_fira_parking_attempt/install/setup.bash
    ros2 run fira_parking wasd_teleop

| Key | Action |
| --- | --- |
| `w` / `s` | drive forward / reverse at 0.5 m/s until changed |
| `a` / `d` | steer left / right one step |
| `c` | centre steering |
| space | stop |
| `q` or Ctrl+C | quit |

## RViz2 and teleop together

    ros2 launch fira_parking fira_parking.launch.py

Keys go to the teleop in that terminal. `q` quits the teleop only; Ctrl+C stops everything.
Pass `use_teleop:=false` to start RViz2 alone.

## RViz2

    colcon build --symlink-install
    source ~/FIRA-2027-simulator/install/setup.bash   # car meshes for RobotModel
    source install/setup.bash
    ros2 launch fira_parking rviz.launch.py

Edit in RViz2 and save with Ctrl+S. With `--symlink-install`, the save goes to
`src/fira_parking/rviz/parking.rviz`.
