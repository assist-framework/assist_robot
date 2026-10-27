#include <assist/robot/ur/UrRobot.h>
#include <assist/core/ObjectFactory.h>

namespace assist::robot::ur {

int UrRobotClass = core::ObjectFactory::RegisterObject()
.add<UrRobot>(R"md(
State and management of a Universal Robots arm (ur_client_library), without ROS. It never moves the robot
(see `UrMove`) and does not need the External Control program.

**Usage**
1. Set `active` to true (or check Active on the panel).
2. Connect a relay of type `UrRobotPanel` to the `robotPanel` output and open its value editor: the panel shows the
   connection, the measures, the control mode, the state of the arm and of the program, and the buttons allowed in
   the current state (power on and brakes, power off, play, stop, restart, unlock a protective stop).

**Control mode**: the robot accepts every command only in **Remote Control** mode (selected on the teach pendant).
In local mode, it only accepts stop and power off.

**Parameters**: `active`, `robot_ip`, `frequency` (RTDE, Hz), `timeout`, `reconnect_period`, `program_file` (loaded
by Play).

**Inputs**: `signal`: updates the outputs with the latest state (typically a `RTScheduler`).

**Outputs**
- `joints`: joint positions in rad, from the base to wrist 3 (same order as the UR3e models).
- `tcpPose`: pose of the tool in mm, in the base frame of the robot.
- `wrench`: force (N) and torque (N.m) at the tool.
- `robotMode`, `safetyMode`, `programRunning`, `connected`: state read through RTDE.
- `remoteControl`, `powered`, `programPlaying`: state read on the dashboard server.
- `robotPanel`: control panel.
)md");

int UrRobotPanelClass = core::ObjectFactory::RegisterData()
.add<UrRobotPanel>(UrRobotPanel::getDescription());

}
