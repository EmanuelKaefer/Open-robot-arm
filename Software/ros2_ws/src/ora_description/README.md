# ora_description

URDF and meshes for the O.R.A 6-DOF arm, generated from `ORA_stl_26_11` (V6_rework). The package targets ROS 2 Jazzy.

## Build & run

```bash
cd ~/ros2_ws/src && unzip ora_description.zip
cd ~/ros2_ws && rosdep install --from-paths src -y --ignore-src
colcon build --packages-select ora_description && source install/setup.bash

ros2 launch ora_description display.launch.py   # RViz + joint sliders
ros2 launch ora_description control.launch.py   # ros2_control with mock hardware
```

## Kinematics (zero pose = arm straight up)

| Joint | Parent → child | Axis | Origin offset (m) | Limits |
|---|---|---|---|---|
| joint_1 | base_link → shoulder_link | z | 0 0 0.170 | ±180° (placeholder) |
| joint_2 | shoulder_link → upperarm_link | x | 0 0 0.0796 | ±95° (CAD collision at ±99°) |
| joint_3 | upperarm_link → forearm_link | x | 0 0 0.200 | −55°/+88° (CAD collision at −57°/+90°) |
| joint_4 | forearm_link → wrist_link | z | 0 0 0.151 | ±180° (placeholder) |
| joint_5 | wrist_link → wrist_pitch_link | y | 0 0 0.127 | ±93° (CAD collision at ±96°) |
| joint_6 | wrist_pitch_link → wrist_roll_link | z | 0 0 0 | ±180° (placeholder) |
| gripper_left_joint | wrist_roll_link → finger_left_link | +y | 0 0.01125 0.1032 | 0–25 mm (placeholder) |
| gripper_right_joint | mimics left, axis −y | | | |

`tool0` sits 0.1114 m above the differential center, on top of the fingers.

## How the CAD was mapped

- The SolidWorks frame uses Y up. In ROS, x = SW Z, y = SW X and z = SW Y, converted from mm to m.
- The archive contains two exports. The one used here is the one with the extra `-1` suffix, posed straight up with J1 at 0°. The other one has J1 rotated.
  - The shoulder-subassembly parts come only from the used export. So does the gripper electronics board.
  - That export has no J2 motor or cycloidal base. They were copied from the J3 drive and moved down by 200 mm, which is the J2–J3 distance.
- Wrist differential, as in the URDF:
  - `wrist_link` holds the housing, both wrist steppers, the belts and pulleys, and both side bevel gears. These parts do not move with joint 5 or joint 6.
  - `wrist_pitch_link` is `Wrist_tilt`, the carrier.
  - `wrist_roll_link` is the pinion plus the whole gripper.
- Fingers: `finger_*_link` = finger mount + MGN7C carriage. 0 = closed (CAD pose).

## Things to check / replace

- **Mass and inertia are estimates.** Printed parts use 700 kg/m³. Aluminium profiles use 2700 kg/m³. The motors use datasheet weights: 23HE30 1.15 kg, 17HE19 0.40 kg, GB4106 0.10 kg. Replace them with SolidWorks Mass Properties for good dynamics.
- Effort and velocity limits are placeholders.
- `urdf/ora.ros2_control.xacro` contains a `DifferentialTransmission` for joint 5 and joint 6. Its actuator reduction is 3, from the 16T to 48T belt stage. If the bevel gears are not 1:1, set the joint_6 reduction to z_side/z_pinion. The mock hardware ignores this transmission. Your own hardware interface has to load it.
- Visual meshes are decimated to at most 12k triangles per part. Collision meshes are a union of per-part convex hulls.

## Files

- `urdf/ora.urdf.xacro`: entry point. Args: `prefix`, `use_ros2_control`, `hardware_plugin`.
- `urdf/ora.xacro`: links and joints macro.
- `urdf/ora.ros2_control.xacro`: ros2_control block and transmission.
- `urdf/ora.urdf`: flattened version, without ros2_control.
