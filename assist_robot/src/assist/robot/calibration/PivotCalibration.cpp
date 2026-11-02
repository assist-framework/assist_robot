#include <assist/robot/calibration/PivotCalibration.h>
#include <assist/core/ObjectFactory.h>

namespace assist::robot::calibration {

int PivotCalibrationClass = core::ObjectFactory::RegisterObject()
.add<PivotCalibration>(R"md(
Position of the tip of a tool by pivot calibration, from the poses of the tool turning around its tip.

**Usage**
1. Put the tip in a fixed rigid hole (conical, it must not slip).
2. While `record` is true (for instance the button 2 of the Touch), turn the tool in all directions around its tip
   (+/- 30 to 45 deg), for a few seconds.
3. When `record` becomes false, the calibration is computed: `tipOffset`, `pivotPoint`, `rms` (mm), `samples`.

**Tip of the tool**: `RigidProduct` with in_A = pose and in_B = `tipOffset`.

**Tip on an axis** (`tip_axis` non zero, for instance `-1 0 0`): the tip is constrained on this axis of the frame of
the tool and only its distance is computed. Use it when the orientation of the device is not accurate (Touch).

**Units**: the offset is in the units of the pose. `units_per_mm` converts the residual and the printed results
to mm (world of Assist in cm: 0.1). Calibrate again if the scale of the pose changes.

**Accuracy**: check by calibrating again in another hole: the difference between the two offsets is the real
accuracy (limited by the accuracy of the device itself).
)md");

}
