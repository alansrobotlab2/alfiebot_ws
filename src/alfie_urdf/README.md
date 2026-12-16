# alfie_urdf

Alfie's robot description: one plain URDF, `urdf/alfiebot.urdf` (no xacro),
and the 64 OBJ meshes it references. The package has no nodes and no launch
files; it only installs the files to its share directory. Bringup feeds the
URDF to robot_state_publisher for TF and `/alfie/robot_description`, and
several packages read it directly for joint limits, kinematics, meshes and
the stereo baseline.

## Contents

| path | |
|---|---|
| `urdf/alfiebot.urdf` | robot `alfiebot`: 28 links, 27 joints (17 revolute, 4 continuous, 1 prismatic, 5 fixed) |
| `meshes/*.obj` | 64 meshes, about 4 MB, referenced as `package://alfie_urdf/meshes/<name>.obj` |

`setup.py` installs `urdf/*.urdf` and `urdf/*.xacro` to `share/alfie_urdf/urdf`
and `meshes/*.obj`, `*.stl` and `*.dae` to `share/alfie_urdf/meshes`; only
`.urdf` and `.obj` files exist. Every body link has visual meshes; collision
meshes exist only for the four wheels and the four gripper fingers. The link
masses add up to 10.07 kg.

## Where it comes from

The URDF and meshes are exported from the CAD model in alfiebot-sim, a
separate project that is not in this workspace; nothing here generates them.
The current set replaced the old one wholesale on 2026-12-05 (commit c891f28,
"new alfiebot.urdf from alfiebot-sim with nav, camera and IMU frames"), which
also moved the camera, IMU and `base_footprint` frames into the URDF, so no
launch file publishes them any more. Earlier changes were edits to the file
itself (back joint zero raised 50 mm and range 0-0.35 m, head joint polarity).

To update: replace `urdf/alfiebot.urdf` and the meshes it names, then check it
(below), build, and restart whatever reads it. Every reader opens the file
once at startup; robot_state_publisher is in the `hw` bringup group.

## Frame tree

```
base_footprint
└── base_link
    ├── back_link                       back_joint (prismatic)
    │   ├── left_shoulder_link          left_shoulder_yaw_joint
    │   │   └── left_arm_upper_link     left_shoulder_pitch_joint
    │   │       └── left_arm_lower_link left_elbow_pitch_joint
    │   │           └── left_wrist_link left_wrist_pitch_joint
    │   │               └── left_hand_link             left_wrist_roll_joint
    │   │                   ├── left_gripper_active_link   left_gripper_active_joint
    │   │                   └── left_gripper_passive_link  left_gripper_passive_joint (mimic)
    │   └── right_shoulder_link ...     (same chain, right_ prefix)
    ├── neck2_link                      head_yaw_joint
    │   └── neck3_link                  head_pitch_joint
    │       └── head_link               head_roll_joint
    │           └── stereo_camera_link  (fixed)
    │               ├── left_camera_optical_frame   (fixed)
    │               └── right_camera_optical_frame  (fixed)
    ├── imu_link                        (fixed)
    └── mecanum_{fl,fr,rl,rr}_link      mecanum_*_joint (continuous)
```

| frame | |
|---|---|
| `base_footprint` | The root, on the floor under the wheel centre, x forward. `base_link` sits 58 mm above it, turned +90 deg in yaw, so `base_link`'s forward is its -y. The odometry (EKF `base_link_frame`, alfie_bringup `ekf.yaml`) publishes `odom -> base_footprint`. |
| `back_link` | Rides the back's linear actuator, 0-0.35 m. Both arms hang from it. |
| `neck2_link` .. `head_link` | The neck is on `base_link`, not the back: raising the back moves the arms, not the head. |
| `stereo_camera_link` | On `head_link`. The two optical frames are +/-29.6 mm from it (59.2 mm baseline, from the lens meshes), in the optical convention (z forward, x right, y down). |
| `imu_link` | On `base_link` at the top of the neck mast, rpy 0 0 pi: chip +X is the robot's right, +Y forward, +Z up (measured on the robot, commit c891f28). |
| `mecanum_*_link` | The wheels. Their joints are not in `/alfie/joint_states` (gen2 reports only fused odometry), so robot_state_publisher publishes no TF for them. |

## Joints

Joint names are the names in `/alfie/joint_states` and in servotool's and the
gesture editor's joint tables.

| joint | type | limits | velocity |
|---|---|---|---|
| `back_joint` | prismatic, +z | 0 .. 0.35 m | 0.048 m/s |
| `head_yaw_joint` | revolute, axis -z | -pi .. pi | 4.71 rad/s |
| `head_pitch_joint` | revolute | -1.047 .. 1.047 (+/-60 deg) | 4.71 |
| `head_roll_joint` | revolute | -0.524 .. 0.524 (+/-30 deg) | 4.71 |
| `{left,right}_shoulder_yaw_joint` | revolute | -0.785 .. 0.785 | 4.71 |
| `{left,right}_shoulder_pitch_joint` | revolute | -1.484 .. 1.484 (+/-85 deg) | 4.71 |
| `{left,right}_elbow_pitch_joint` | revolute | -1.571 .. 1.571 | 4.71 |
| `{left,right}_wrist_pitch_joint` | revolute | -0.785 .. 1.571 | 4.71 |
| `{left,right}_wrist_roll_joint` | revolute | -1.571 .. 1.571 | 4.71 |
| `{left,right}_gripper_active_joint` | revolute | -0.087 .. 0.785 | 4.71 |
| `{left,right}_gripper_passive_joint` | revolute, mimics the active joint x -1 | -0.785 .. 0.087 | 4.71 |
| `mecanum_{fl,fr,rl,rr}_joint` | continuous | | |

The servo joints' effort limit is 2.94, except the shoulder pitch at 5.88
(that joint is a pair of servos, bus ids 2 and 3); the back's is 100.
servotool and alfie_gestures take the back's limit from the firmware's
measured stroke (picobackdriver, 0.35 m) rather than from here; the two agree.

## Who uses it

| user | what for |
|---|---|
| alfie_bringup `bringup_hw.launch.py` | robot_state_publisher in namespace `alfie`, `robot_description` read from the installed file. It publishes `/alfie/robot_description` and TF on `/alfie/tf` and `/alfie/tf_static`, from `/alfie/joint_states`. |
| alfie_bringup `master_low_status` | publishes `/alfie/joint_states`: the 15 servo joints under their URDF names, both passive gripper joints as the negated active ones, and `back_joint` |
| alfie_tools servotool | clamps commands to the URDF joint limits (`joint_config.apply_urdf_limits`; +/-pi when the package is not installed) |
| alfie_gestures `model.py` | joint limits and forward kinematics; the gesture editor serves the meshes to the Foxglove Gesture Editor panel's 3D view |
| alfie_vr `vr_monitor` | serves the meshes at `/meshes/` to the VR web UI. `kinematics.py` keeps a hand-copied table of the arm limits. |
| alfie_depth `urdf_geometry.py` | the stereo baseline from the two optical frames, a cross-check for the stereo calibration (`stereo_calibrate_node`, `cad_baseline_check`) |
| alfie_gr00t `data_recorder` | records `/alfie/robot_description` into each episode bag |

## Checking it

```bash
check_urdf src/alfie_urdf/urdf/alfiebot.urdf                # parses, prints the link tree
python3 -m pytest src/alfie_depth/test/test_urdf_geometry.py  # stereo baseline is 59.2 mm
ros2 topic echo --once /alfie/robot_description | head      # what robot_state_publisher loaded
```

The package has no tests of its own. When the file changes, also check that
every `package://alfie_urdf/meshes/...` it names exists in `meshes/` (all 64
do now) and that the joint names above are unchanged: master_low_status,
servotool and alfie_gestures look joints up by name.

`package.xml` lists robot_state_publisher, joint_state_publisher,
joint_state_publisher_gui and xacro as exec dependencies, but nothing in this
package runs them.
