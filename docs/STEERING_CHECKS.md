# Steering checks for the lab LIMO

Why: on the R1 track every controller sat at the steering limit and drifted to the outside of the curves. The logs from 2026-11-07 show the robot reaches only about half the curvature it is asked for (gain about 0.5; `hw_check`: 57 % left, 43 % right) and turns no tighter than 0.85 m left / 0.92 m right. AgileX specifies 0.4 m in Ackermann mode (LIMO PRO manual). With the remote, the wheels steer like a car and the modes switch correctly, so the hardware is fine. The open question is the ROS path: `limo_base` driver -> base.

Our code (`limo_mocap_suite`) is not the cause: the same controllers track R1 within 0.2-0.8 cm in simulation, speed and trim measure correctly, and the steering is converted exactly as the LIMO driver expects (`run_manager.py`, `angular.z = v tan(steer) / L`).

## Suspect: the Foxy `limo_base` driver

In AgileX's `limo_ros2-foxy` (`limo_base/src/limo_driver.cpp`):

```cpp
this->declare_parameter("use_mcnamu");                              // :43, no default
this->get_parameter_or<bool>("use_mcnamu", use_mcnamu_, "false");   // :50, "false" is a string -> true
if (use_mcnamu_) { motion_mode_ = MODE_MCNAMU; enableMcMode(); }    // :58, :75
```

`limo_base.launch.py` does not set `use_mcnamu`, so the string fallback is used, and a string converted to bool is `true`. The driver then treats every `cmd_vel` as Mecanum: `setMotionCommand(linear.x, angular.z, linear.y, 0)` (`:463`), so it sends a yaw rate with steering angle 0, and stops reading the real mode from the base (`:250`). The base may then steer with its own model, which would give a different gain. The lab robot runs a modified copy (it listens on `/limo1/cmd_vel`), so check before changing anything.

## Checks, in order

Mocap and `phasespace_bridge` running, robot in clear space, `source tools/lab_setup.sh` first.

| # | Check | How | Good | Points to the driver |
|---|---|---|---|---|
| 1 | Driver start-up log | look at the output of the robot's `limo_base` | no `use_mcnamu :` line | `use_mcnamu :` printed |
| 2 | Mode seen by ROS | `ros2 topic echo /limo1/limo_status --once` (or `/limo_status`) | `motion_mode: 1` (Ackermann) | `motion_mode: 2` (Mecanum) |
| 3 | Light and latches | look | green, latches pulled up, long line forward | yellow (4-wheel diff) or blue (Mecanum) |
| 4 | Full lock with the remote | drive a slow full-left circle with the remote, record (below) | radius about 0.4-0.46 m | |
| 5 | Full lock through ROS | same speed through ROS (below), record | same radius as step 4 | radius about 0.85 m while the remote gives about 0.4 m |
| 6 | Right side | repeat 4 and 5 turning right | about the same as left | |

Record a circle (one terminal), Ctrl-C after one or two full turns:
```bash
ros2 topic echo /hardware_odom --field pose.pose.position --csv > remote_full_left.csv
```
Full lock through ROS (another terminal), then stop and send zero:
```bash
ros2 topic pub -r 10 /limo1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.15}, angular: {z: 0.6}}"
```
```bash
ros2 topic pub --once /limo1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.0}, angular: {z: 0.0}}"
```
Name the files `remote_full_left.csv`, `ros_full_left.csv`, `remote_full_right.csv` (`angular.z` -0.6), `ros_full_right.csv`, and send them back with the logs; the radius is fitted on the main machine.

Optional, exact steering angle reported by the base (stop `limo_base` first; both use the serial port). The function names are from the LIMO manual; check the arguments in `limo_base/script/limomove.py` on the robot:
```python
from pylimo import limo
import time
l = limo.LIMO(); l.EnableCommand()
print('mode', l.GetControlMode())          # 1 = Ackermann, 0 = 4-wheel diff, 2 = Mecanum
for a in (0.0, 0.2, 0.4, -0.2, -0.4):      # requested steering (rad)
    for _ in range(40):
        l.SetMotionCommand(linear_vel=0.0, steering_angle=a); time.sleep(0.05)
    print(a, '->', l.GetSteeringAngle())
```

## What to do with the result

| Result | Action |
|---|---|
| Steps 1/2 show Mecanum, or step 5 is much wider than step 4 | Set `use_mcnamu` to false in the robot's `limo_base` launch: add `'use_mcnamu': False` to its `parameters={...}`. Power-cycle the robot, redo checks 2 and 5, then `ros2 launch limo_mocap_suite hw_check.launch.py drive:=true`. Run the suites without `steer_gain`. |
| Steps 4 and 5 both about 0.85 m | The base's own steering range is limited. Try the app's "veer calibration" (manual 1.9); otherwise keep the `steer_gain` workaround and ask AgileX. |
| Everything matches the spec (about 0.4 m) | Re-run `hw_check drive:=true`; if the arcs are near 100 %, run the suites without `steer_gain`. |

Setting `use_mcnamu` to false explicitly is harmless if it is already false.

## Workaround until then

Commit `6fd715b` adds `steer_gain`: the controller asks the driver for more curvature so the robot turns as wanted, and `max_steer` is set to the robot's real limit.
```bash
ros2 launch limo_mocap_suite compare_lap.launch.py laps:=2 'controller_params:=steer_gain:=0.5 steer_gain_right:=0.43 max_steer:=0.215'
```
It cannot make the robot turn tighter than about 0.85-0.92 m, so R1 stays close to the limit. Do not use it once the robot reaches the spec radius.
