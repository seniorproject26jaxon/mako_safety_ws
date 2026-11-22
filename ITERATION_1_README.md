# Mako Safety Core - Iteration 1 (Frame Normalization)

Iteration 1 normalizes incoming `/pointer_tip_point` (`geometry_msgs/msg/PointStamped`) coordinates into standard meters and transforms them via `tf2` (`PointerTipTransformer`) into the femur reference frame.

## Build
    cd ~/mako_safety_ws
    source /opt/ros/humble/setup.bash
    colcon build --packages-select mako_safety_core --symlink-install
    source install/setup.bash

## Run With Custom Frames and Scale
    source /opt/ros/humble/setup.bash
    source ~/mako_safety_ws/install/setup.bash
    ros2 run mako_safety_core risk_evaluator_node --ros-args \
      -p pointer_source_frame:=blunt_tip_frame \
      -p femur_frame:=femur_bone_frame \
      -p tip_scale_to_meters:=0.001
