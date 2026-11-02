#include <assist/robot/ur/UrRobot.h>
#include <assist/core/ObjectFactory.h>

namespace assist::robot::ur {

int UrRobotClass = core::ObjectFactory::RegisterObject()
.add<UrRobot>(R"md(
Universal Robots arm driven from Assist (ur_client_library), without ROS, with the API of the haptic devices
(like `Touch`): own thread paced by the robot (500 Hz), `sync` to start and stop the following, `step` emitted at
each cycle.

**Pins**
- `end_effector` (out): pose of the tool, in the frame set by `base_position`, `base_orientation`,
  `tool_orientation` and `scale` (world of Assist in cm: the mm of the robot are converted; `scale` = 1: real size).
- `target` (in): pose of the tool to reach, in the same frame.
- `joints` (out): joint positions (rad, base -> wrist 3), `std::vector<double>` (TypeConv to RobotJoints).
- `sync` (in): resume = start the continuous following, pause = stop it. To drive it with a button of the stylus:
  `ButtonControl` (plugin assist_haptics), `pressed` = the button, `control` -> `sync`.
- `step`, `force`: haptic API (`force` is not used yet).

**Usage** (all the settings are hidden parameters, set on the tabs **Robot** and **Motion** of the inspector, shown
when the block is selected; plugin assist_robot_ur_imgui)
1. Robot tab: check Active (the ROS driver must not run: same ports), power on, then Play (Remote Control mode)
   or start the External Control program on the teach pendant.
2. Motion tab: point to point (moveJ with the IK of the robot, or moveL) with Go, or continuous following of
   `target` started with Go / Stop or with `sync` (resume = follow, pause = stop). Following: IK computed in
   Assist on the calibrated model from the previous joints (no change of configuration), joints sent in servoj.

**Safety**
- Speeds clamped (1 rad/s, 250 mm/s, 90 deg/s). The speed slider of the teach pendant applies.
- Following: trapezoidal profile on the tool (speed and acceleration limited, braking before the target), then on
  each joint (fraction `joint_limit_ratio` of the joint limits read on the robot). If the target is out of reach
  (joint limit, singularity, change of configuration), the robot holds its position. Without command for 20 ms,
  the robot program stops. A TCP offset set on the teach pendant is not supported (following refused).
- Setting `active` to false cancels the motion and releases the robot.
)md");

}
