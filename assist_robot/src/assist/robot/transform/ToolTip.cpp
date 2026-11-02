#include <assist/robot/transform/ToolTip.h>
#include <assist/core/ObjectFactory.h>

namespace assist::robot::transform {

int ToolTipClass = assist::core::ObjectFactory::RegisterObject()
.add<ToolTip>(R"md(
Pose of the tip of a tool from the pose of the tool and a fixed offset in the frame of the tool:
tip = pose.center + pose.orientation * offset, with the orientation of the tool.

The offset is in the units of the pose (cm in the world of Assist), for instance the `tipOffset` of a
`PivotCalibration`. Geomagic Touch of the lab (`Touch`, `tool_orientation` = identity): offset = 0.444 0.014 -3.419 cm.
)md");

}
