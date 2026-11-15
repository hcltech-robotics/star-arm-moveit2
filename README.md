# Starai Arm 机械臂-ROS2 Moveit 使用教程 Starai Arm Manipulator - ROS2 MoveIt Guide

<div align="center">
  <div style="display: flex; gap: 1rem; justify-content: center; align-items: center;" >
    <img
      src="images\viola_and_violin.jpg"
      alt="Viola and Violin arms"
      title="Viola and Violin arms"
      style="width: 80%;"
    />
    <img
      src="images\cello.jpg"
      alt="Cello arm"
      title="Cello arm"
      style="width: 80%;"
    />
  </div>
</div>

## How this fork differs from upstream

Forked from [Welt-liu/starai-arm-moveit2](https://github.com/Welt-liu/starai-arm-moveit2)
(ROS 2 Humble, Python driver node). We wanted the arms on ROS 2 Jazzy with standard
`ros2_control`, smooth MoveIt motion and leader-arm teleop.

* **New driver:** [`starai_hardware`](src/starai_hardware/README.md), a C++ `ros2_control`
  hardware interface that talks to the Fashion Star servos directly, with no Python SDK.
  MoveIt uses the standard joint trajectory and gripper controllers. The driver reads and
  commands all servos at 100 Hz. Upstream publishes joint states at about 33 Hz, and sends
  the servos one move per MoveIt waypoint, each stretched by 400 ms.
* **One bringup for both arms:** `starai_bringup` (`arm:=cello|viola`) starts the driver,
  controllers, MoveIt and RViz.
* **Teleop:** the Violin acts as a hand-moved leader (read-only, torque off), and the Cello or
  the Viola follows it.
* **Fixed:**
  * The arm no longer jumps to zero at startup. It holds its pose and only moves to rest if
    it is already close.
  * No hold jitter.
  * The gripper holds an object without overheating.
  * Cello joint limits, rest pose and gripper are measured on the real arm.
  * Viola gripper URDF limit.
* **Removed:** the Python driver, the per-arm controller nodes, the pose read/write demos,
  Gazebo, the bag recorder and the VR pose tracking.


## Setup

Ubuntu 24.04, ROS 2 Jazzy, MoveIt 2. No Python servo SDK is needed: the driver speaks the
Fashion Star protocol itself.

```bash
sudo apt install ros-jazzy-moveit ros-jazzy-ros2-control ros-jazzy-ros2-controllers
mkdir -p ~/starai_ws/src && cd ~/starai_ws/src
git clone https://github.com/hcltech-robotics/star-arm-moveit2.git
cd ~/starai_ws
rosdep install --from-paths src --ignore-src -y
colcon build
source install/setup.bash
```

## Packages

| package | contents |
|---|---|
| [`starai_hardware`](src/starai_hardware/README.md) | `ros2_control` driver for the Fashion Star servo bus |
| `starai_bringup` | `bringup.launch.py` (any arm) and `teleop.launch.py` (Violin -> Cello or Viola) |
| `cello_description`, `viola_description` | URDF and meshes |
| `cello_moveit_config`, `viola_moveit_config` | MoveIt config, controllers, limits, named poses |

The Violin has no packages of its own: it is the Viola's description in read-only mode.

## Run an arm

```bash
ros2 launch starai_bringup bringup.launch.py arm:=cello port:=/dev/ttyUSB0
ros2 launch starai_bringup bringup.launch.py arm:=viola port:=/dev/ttyUSB0
```

This starts the driver, the arm and gripper controllers, MoveIt and RViz. If the arm is
within 15 deg of its `rest` pose (e.g. parked), it then moves there (`startup_pose:=''` to
stay put). Plan and execute in RViz, or use the `arm_controller` / `hand_controller`
actions directly.

Without an arm:

```bash
# simulated joints
ros2 launch starai_bringup bringup.launch.py arm:=viola use_mock_hardware:=true
# simulated servo bus: runs the real driver
ros2 run starai_hardware fake_fashionstar_bus.py --link /tmp/ttyFAKE &
ros2 launch starai_bringup bringup.launch.py arm:=viola port:=/tmp/ttyFAKE
```

## Teleop: Violin leads, Cello or Viola follows

Connect both arms, then:

```bash
ros2 launch starai_bringup teleop.launch.py arm:=cello follower_port:=/dev/ttyUSB0 leader_port:=/dev/ttyUSB1
```

* The Violin runs the same driver read-only, in the `/violin` namespace: torque stays off,
  no motion command is ever sent to it, and it publishes `/violin/joint_states`.
* The Violin's joint zeros and directions match the followers, so angles pass through
  unchanged (checked against the Cello).
* At start (and after the leader goes silent), the follower moves to the Violin's pose at
  0.3 rad/s, then follows at up to 1.5 rad/s per joint. There is no collision checking.
* The Violin's trigger is mapped linearly onto the follower's gripper
  (`leader_gripper_open/closed` and `follower_gripper_open/closed` on the `teleop` node).
  A grasped object is held where the fingers were blocked, so holding it does not
  overheat the gripper. With `limit_grip` (default on) teleop then sends no further closing
  goals until the trigger opens past the fingers; `limit_grip:=false` streams every change.
* MoveIt is off by default (`use_moveit:=true` to start it as well).

Use a stable device name per arm (udev rule, see the driver README) so the leader and
follower ports don't swap.

### Record and replay

```bash
ros2 bag record -o bags/teleop_$(date +%Y%m%d_%H%M%S) /violin/joint_states /joint_states \
  /arm_controller/joint_trajectory /tf /tf_static /robot_description \
  /camera/color/image_raw /camera/color/camera_info /camera/depth/image_raw /camera/depth/camera_info
ros2 launch starai_bringup replay.launch.py bag:=bags/teleop_20261115_102903 arm:=cello
```

Replay runs teleop without the Violin and plays only `/violin/joint_states` (after `delay`,
default 5 s), so the follower moves as it did live. `rate:=0.5` plays at half speed. Put
objects back where they were: nothing checks that a grasp succeeded.

## Wrist camera (Cello)

An Orbbec Gemini 305 on a printed mount glued to the gripper housing (link6). The mount is
generated by `cello_description/cad/gemini305_mount.py` (print `cad/gemini305_mount.stl`
plate-down with supports, camera on 2x M3x8).

```bash
ros2 launch starai_bringup bringup.launch.py arm:=cello with_camera:=true
ros2 launch starai_bringup teleop.launch.py arm:=cello with_camera:=true ...
ros2 launch starai_bringup camera.launch.py   # driver only, next to a running bringup
```

* `with_camera:=true` adds `camera_mount` (mount + camera, with collision geometry, so MoveIt
  plans around it) and `camera_link` (front glass, from the CAD model) to the Cello URDF and
  SRDF, and starts the Orbbec driver (`ros-jazzy-orbbec-camera`, `camera_name:=camera`).
* Topics: `/camera/color/image_raw`, `/camera/depth/image_raw`, `/camera/depth/points`, and
  the RGB cloud `/camera/depth_registered/points` (`colored_cloud:=false` on camera.launch.py to skip it).
* The driver needs the Orbbec udev rules that know the Gemini 305 (USB ID `2bc5:0840`):
  `sudo cp /opt/ros/jazzy/share/orbbec_camera/udev/99-obsensor-libusb.rules /etc/udev/rules.d/`,
  then `sudo udevadm control --reload && sudo udevadm trigger` and replug the camera.

## Teach mode and recording

```bash
ros2 run starai_hardware teach_mode on CelloSystem    # torque off, joint states keep publishing
ros2 bag record /joint_states                        # record while moving the arm by hand
ros2 run starai_hardware teach_mode off CelloSystem   # hold the current pose again
```

The hardware component is `CelloSystem` or `ViolaSystem`.

## FAQ

如果rivz2界面出现频闪，可以尝试以下指令/
If you experience flickering in the RViz2 interface, try the following commands:

  ```bash
  export QT_AUTO_SCREEN_SCALE_FACTOR=0
  ```
<!-- markdownlint-enable MD033 -->