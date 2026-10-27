#include <assist/robot/ur/UrMove.h>
#include <assist/core/ObjectFactory.h>

namespace assist::robot::ur {

int UrMoveClass = core::ObjectFactory::RegisterObject()
.add<UrMove>(R"md(
Motions of a Universal Robots arm from Assist (ur_client_library), without ROS.

**Usage**
1. Set `active` to true (the ROS driver must not run: same ports), then start the External Control program
   on the teach pendant. `ready` becomes true.
2. Point to point (`continuous` = false): each signal on `go` sends one motion: moveJ to `targetJoints`
   (`linear` = false) or moveL in a straight line to `targetPose` (`linear` = true).
3. Continuous (`continuous` = true): a signal on `go` starts the following of `targetJoints` (500 Hz). Refused if
   the target is further than `start_tolerance` from the robot: do a point to point motion first.
   Setting `continuous` back to false stops the following.

All the parameters (`active`, speeds...) can be connected to other blocks.

**Safety**
- Speeds are clamped (1 rad/s, 250 mm/s). The speed slider of the teach pendant applies.
- Continuous: the command moves at most at `stream_speed` and `stream_acceleration`, and slows down before the
  target to stop on it, whatever the target does. Without command for 20 ms,
  the robot program stops.
- Point to point: if Assist stops sending its keepalive during a motion, the robot program stops after 200 ms.
- Setting `active` to false cancels the motion and releases the robot.

**Inputs**: `go` (signal), `tick` (signal from a `RTScheduler`, refreshes the outputs and the followed target),
`targetJoints` (rad), `targetPose` (mm, base frame).

**Outputs**: `ready`, `moving`, `following`, `lastSucceeded`, and `movePanel`: connect a `UrMovePanel` relay and open
its value editor to see all the settings, the targets and the go / stop buttons.
)md");

int UrMovePanelClass = core::ObjectFactory::RegisterData()
.add<UrMovePanel>(UrMovePanel::getDescription());

}
