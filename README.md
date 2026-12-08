# frcobot_ros2

This is the ROS 2 API project for the Fairino robot. It provides a series of functions based on the Fair SDK API that have been simplified, allowing users to call them through service messages.

This fork is built against robot controller software V4.0.2 (`fairino_hardware` V3.0.0, bundled SDK `libfairino` 2.4.2).
It has not been tried with a V3.8.x controller. The earlier V3.8.4 driver does not work with a V4.0.2 controller:
`SetLoadCoord` fails with `-4` and `/nonrt_state_data` carries garbage.

## Why this fork

The upstream implementation hardcoded several motion parameters, making runtime tuning impossible without recompilation.

**Gripper control** — `MoveGripper` hardcoded `max_time = 30000` ms and `block = 1`, making it impossible to tune gripper timeout or run in non-blocking mode from the caller side.

This fork refactors `MoveGripper` in [fairino_hardware/src/command_server.cpp](https://github.com/FAIR-INNOVATION/frcobot_ros2/blob/7c683cf63f2c94587a5197c67fd0a80dc886b7ad/fairino_hardware/src/command_server.cpp#L946-L965) to:

- Accept `max_time` and `block` as dynamic parameters passed by the client.
- When `block = 0` (blocking; `1` is non-blocking), wait for the gripper in the driver: the SDK call returns before the gripper has moved, so the driver polls `GetGripperMotionDone` every 50 ms for up to `max_time` ms.
- Wait in two phases. Right after the command the motion-done flag still describes the previous motion, so the driver first waits for the flag to clear and then for it to set again. A command for the position the gripper already holds never clears the flag; that first wait ends after 300 ms.
- Surface gripper faults via `RCLCPP_WARN` (ROS 2 logger) if `fault != 0` is detected during the poll.

This is required for applications that need fine-grained control over gripper behavior — for example, coordinating gripper motion with arm trajectories where a fixed 30-second blocking wait is unacceptable.

**Motion blending** — The upstream `MoveL` command always used a fixed blend radius read from the Fairino parameter server (`MoveL_blendR`), requiring a separate `SetParameters` service call before each motion to change it.

This fork extends `MoveL` in `fairino_hardware/src/command_server.cpp` to accept an optional inline blend radius as a 5th argument. When provided, it overrides the parameter server value for that call only; when omitted, the parameter server value is used as before (fully backward compatible).

The `MoveTool` action interface (`techmagic_arm_commander_interfaces/action/MoveTool.action`) is extended with a `blend_radius` field (metres), which the `techmagic_fairino_commander` passes inline to `MoveL`. This lets callers vary blend radius per motion goal — useful for distinguishing transit moves (large radius, smooth arc) from precision approach moves (zero or small radius, sharp stop) without touching the parameter server.

**Per-call MoveJ blend time** — `MoveJ` takes an optional 9th argument, `blendT`, after the four external
axes: `MoveJ(CART1,speed,tool,user,e1,e2,e3,e4,blendT)`. `-1` blocks until the move ends, `0`–`500` (ms) queues
it non-blocking. It overrides the `MoveJ_blendT` parameter for that call only; calls without it are unchanged.

**Stop service** — `fairino_stop_motion_service` (`std_srvs/srv/Trigger`) stops the arm even while a blocking
`MoveJ`/`MoveL` is in flight. The command service handles one call at a time, so `StopMotion()` sent through it
only runs after a blocking move has finished. The stop service runs on its own callback group and sends
`StopMotion` to the controller on its own XML-RPC connection. `StopMotion()` on the command service is unchanged.

```bash
ros2 service call /fairino_stop_motion_service std_srvs/srv/Trigger
```

**Inverse-kinematics reference** — `MoveJ`/`MoveL` on a `CART` point solve the inverse kinematics nearest the
robot's current joints. For a motion queued behind another one that is the wrong reference, and the pre-check can
reject a reachable pose or pick another arm posture. Two additions let the caller supply the reference:

- `CARTPoint` takes either 7 fields, as before, or 13 in total: the same 7 followed by six reference joints,
  `CARTPoint(idx,x,y,z,rx,ry,rz,j1,j2,j3,j4,j5,j6)`. `MoveJ`/`MoveL` on a 13-field point then solve nearest
  `j1`–`j6` (deg). A 7-field point behaves as before.
- `GetInverseKinRef(type,x,y,z,rx,ry,rz,j1,j2,j3,j4,j5,j6)` returns `code,j1,...,j6` like `GetInverseKin`, solved
  nearest the given joints.

Both parse every field strictly: an empty, partly numeric or non-finite field is refused with `-1` and nothing is
stored. One exception: a single trailing comma is ignored, not read as an empty field, so
`CARTPoint(1,10,20,30,0,0,0,)` is accepted as a 7-field point and stores (or overwrites) point 1.

**Error codes from the kinematics pre-check** — when the forward or inverse kinematics pre-check of `MoveJ`/`MoveL`
fails, the reply is the SDK error code (see `ErrorCode_lnstruction.pdf`), not a bare `-1`.

**Controller IP** — both `ros2_cmd_server` and the `ros2_control` hardware interface read the controller address
from the `ROBOT_IP` environment variable, falling back to `192.168.57.2`
([controller_ip.h](fairino_hardware/include/fairino_hardware/controller_ip.h)). The hardware interface prefers its
`controller_ip` hardware parameter when the URDF sets one.

**Robot state feedback** — `nonrt_state_data` (`fairino_msgs/msg/RobotNonrtState`) is published by the command
server node from the SDK's state package, as in the vendor's V4.0.2 driver, with these differences:

- It has its own callback group, so it keeps publishing while the command service is inside a blocking
  `MoveJ`/`MoveL`. In the vendor's driver it shares the command service's group and stops for that time.
- It is published at 10 Hz, the rate of the V3.8.4 driver, not 100 Hz.
- Nothing is published while the SDK has no connection or the state cannot be read; the driver logs a warning
  every 5 s. The vendor's driver publishes a message of zeros with `reconnect_flag = 1`.
- The vendor's 10 Hz `ping` of a hard-coded `192.168.58.2` is removed.
- The vendor's `CNDE_recv_thread` node is not started. It only fills shared memory for the vendor's
  `srv_test_client` example, which therefore does not work with this fork.
- No SDK log file is opened at start (the vendor's path is `/home/fairino/...`). Send `LoggerInit(...)` through
  the command service to get one.

Every consumer of `fairino_msgs` must be rebuilt together with the driver: `RobotNonrtState` has new fields.

**Log language** — driver log messages are English. Switch to Chinese by enabling `CHN_VERSION` instead of
`ENG_VERSION` in [version_control.h](fairino_hardware/include/fairino_hardware/version_control.h) and rebuilding.

## Gripper and arm motion in parallel

The controller runs commands in the order they are queued. A gripper move overlaps an arm move only when the
**arm move is queued non-blocking first and `MoveGripper` is sent after it with `block = 1`**:

```bash
ros2 service call /fairino_remote_command_service fairino_msgs/srv/RemoteCmdInterface \
  "cmd_str: MoveL(CART1,30,1,1,0)"                    # blend 0 = non-blocking
ros2 service call /fairino_remote_command_service fairino_msgs/srv/RemoteCmdInterface \
  "cmd_str: MoveGripper(1,80,50,1,5000,1)"            # index,pos,vel,force,max_time,block=1
ros2 service call /fairino_remote_command_service fairino_msgs/srv/RemoteCmdInterface \
  "cmd_str: MoveL(CART1,30,1,1,-1)"                   # same target, blocking: returns when arm AND gripper are done
```

Measured on an FR5 (controller V3.8.4.6, before the move to V4.0.2):

- The gripper runs in parallel only with the segment it is sent right after. A motion queued **after**
  `MoveGripper` waits until the gripper has finished, with `block` 0 or 1.
- `MoveGripper` before a motion, a blocking motion before `MoveGripper`, or `MoveGripper` from a Lua
  `NewAuxThread` all run one after the other.
- With `block = 0` this driver waits for the gripper itself (see above), so the call blocks.

`techmagic_fairino_commander`'s `move_tool_with_gripper` action uses this pattern.

## Installation

Clone this repository; the default branch, `main`, is the one to build:

```bash
git clone git@github.com:TechMagicKK/frcobot_ros2.git
cd frcobot_ros2
```

Build it in a ROS 2 workspace and start the command server:

```bash
colcon build --packages-up-to fairino_hardware
source install/setup.bash
ROBOT_IP=192.168.57.2 ros2 run fairino_hardware ros2_cmd_server
```

`main` started from the `tags/V3.0.0_RobotV3.8.4` tag of the [FAIR-INNOVATION repository](https://github.com/FAIR-INNOVATION/frcobot_ros2.git).
`fairino_hardware` now holds the vendor's `fairino_hardware_v4_0_2` directory from the tag below, under the
package name `fairino_hardware`, with this fork's changes on top:

```bash
git clone https://github.com/FAIR-INNOVATION/frcobot_ros2.git
cd frcobot_ros2
git checkout tags/V3.0.0_RobotV4.0.2_ubuntu24.04
```

> **Note:** You do not need to clone `FAIR-INNOVATION/frcobot_ros2.git` — this is shown here for reference only.

The upstream command reference is `API_Instruction.pdf` in the repository root.
