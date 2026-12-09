# Tool-end Lua script for the Robotiq gripper

`AXLE_LUA_End_Robotiq.lua` runs on the robot's tool-end board and drives a Robotiq 2F-85 / 2F-140 over Modbus RTU.
It replaces the controller's built-in Robotiq driver ("end Lua open protocol" in the FAIRINO manual).
`MoveGripper`, `ActGripper` and the gripper feedback keep working as before, so the ROS driver needs no change.

It is kept here so that a new robot, or a robot whose tool-end board was replaced, can be given the same script.
The file is the one in use on our robots: byte-identical to the copy stored on the controller on 2026-12-09
(8,489 bytes).

## Why

The built-in driver reports a gripper move as done late. In our pick-and-place test on controller V4.0.2 the
gripper step took 0.36 to 0.42 s with this script and about 1.3 s with the built-in driver.

## What the script does

- An opening move always runs at full speed and force. A move counts as opening when its target is at least
  about 1 % of the travel more open than the position read just before it.
- Any other move (closing) uses the stored speed and force. At every start of the tool-end board these are
  50 % and 1 %, the grasp values of the ROS driver. The speed and force given to `MoveGripper` are stored only
  while the controller's speed and torque functions are on (see step 6 below); they are normally off, because
  each of them delays every move.
- At its own start the script resets and activates the gripper once. The stroke that follows shows that it runs.
- It talks to Modbus slave ID 9, the Robotiq default.

The comment at the top of the script has the details.

## Putting it on a robot

This works on controller V4.0.2. On V3.8.4 the tool-end board rejected every file we uploaded.

1. Disable the robot.
2. In the WebApp open Initial Settings → Peripherals → gripper → Custom Protocol and upload the file as it is.
   The name must start with `AXLE_LUA_End`. The upload only stores the file on the controller.
3. Open "custom protocol uploaded", select the entry of the file (shown as `Custom_End_Robotiq`) and press
   **Apply**. This writes it to the tool-end board.
4. When the WebApp asks for a restart, power-cycle the control box. Its services need about a minute before
   they accept connections again.

Do not upload with the SDK (`AxleLuaUpload`, or `SlaveFileWrite` directly). On V4.0.2 three uploads that way,
one of them a file known to work, all ended in "end Lua file is abnormal".

To check what the controller has stored (it keeps the file with an 8-byte header in front of the same text):

```bash
curl -sk "https://192.168.57.2/action/download?pathfilename=/root/web/file/axle/axle_lua/custom/AXLE_LUA_End_Robotiq.lua" \
  | tail -c +9 | cmp - AXLE_LUA_End_Robotiq.lua && echo identical
```

## Switching the controller to the script

Once the script is on the tool-end board, these calls switch from the built-in driver to it. We send them over
the controller's XML-RPC port (20003) with the ROS stack idle:

| Step | Call | Meaning |
| --- | --- | --- |
| 1 | `ResetAllError()`, `ActGripper(1,0)` | reset the gripper first |
| 2 | `SetAxleCommunicationParam(7,8,1,0,20,3,10)` | 115200 baud, 8 data bits, 1 stop bit, no parity, timeout 20 ms, 3 retries, period 10 ms |
| 3 | `SetGripperConfig(97,0,0,0)` | gripper handled by the Lua protocol |
| 4 | `SetAxleLuaEnable(1)` | turn the protocol on |
| 5 | `SetAxleLuaEnableDeviceType(0,1,0,0,0)` | device type: gripper |
| 6 | `SetAxleLuaGripperFunc(1, ...)` with entries 1, 2, 6, 7 and 9 set to 1, the rest 0 | functions the controller uses: initialize, set position, read status, read init state, read position |
| 7 | wait 4 s, then `ResetAllError()`, `ActGripper(1,1)` | the script activates the gripper at its start; this sets the controller's own "active" flag |

Without step 5 the script returns no status: the position stays 0 and a move ends in controller error 8-1.

These settings survive a power cycle of the control box. The stored speed and force do not: they are back at
50 % and 1 % after every start.

To store another closing speed or force: set entries 3 and 4 as well in step 6, send one `MoveGripper` with the
wanted values to the position the gripper already holds, then set the entries of step 6 again.

## Going back to the built-in driver

`SetAxleLuaEnable(0)`, `SetAxleLuaEnableDeviceType(0,0,0,0,0)`, then configure the gripper as a Robotiq again
(`SetGripperConfig(1,0,0,0)`, or the gripper configuration page of the WebApp), reset it, wait 2 s and activate
it. Activating sooner gave a gripper fault on the first move.
